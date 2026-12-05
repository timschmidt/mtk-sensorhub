//! Sampling the SH5001 for the kernel, and the virtual sensors computed from
//! it: at the fastest rate any enabled sensor asks for (50 Hz for event
//! sensors alone), into the data ring.

use core::sync::atomic::Ordering;

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};

use super::sh5001::{self, Sh5001};
use crate::fusion::{self, Attitude, Bias, Chop, Motion, Steps};
use crate::hub::{self, GAIN, QUATERNION_GAIN, action, sensor};
use crate::{clock, log};

/// Sensors sampled continuously at their rate.
const CONTINUOUS: [u8; 10] = [
    sensor::ACCELEROMETER,
    sensor::GYROSCOPE,
    sensor::ACCELEROMETER_UNCALIBRATED,
    sensor::GYROSCOPE_UNCALIBRATED,
    sensor::GRAVITY,
    sensor::LINEAR_ACCELERATION,
    sensor::GAME_ROTATION_VECTOR,
    sensor::ROTATION_VECTOR,
    sensor::GEOMAGNETIC_ROTATION_VECTOR,
    sensor::ORIENTATION,
];
/// How old a magnetometer reading may be and still steer the heading.
const FIELD_MAX_AGE_NS: u64 = 250_000_000;
/// Sensors that report events; they need the IMU at 50 Hz.
const EVENTS: [u8; 7] = [
    sensor::WAKE_GESTURE,
    sensor::SIGNIFICANT_MOTION,
    sensor::STEP_DETECTOR,
    sensor::STEP_COUNTER,
    sensor::DEVICE_ORIENTATION,
    sensor::STATIONARY_DETECT,
    sensor::MOTION_DETECT,
];
const EVENT_PERIOD_NS: u32 = 20_000_000;

fn milli(v: [f32; 3]) -> [i32; 3] {
    v.map(|c| (c * GAIN as f32) as i32)
}

fn on(t: u8) -> bool {
    hub::period(t) != 0
}

async fn send(t: u8, now: u64, values: [i32; 6]) {
    hub::send_data(t, action::DATA, now, values).await;
}

#[embassy_executor::task]
pub async fn run() {
    while !clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        Timer::after_millis(100).await;
    }
    let mut imu = Sh5001::new();
    // After a reset the chip may need a moment: keep trying.
    let mut tries = 0u32;
    loop {
        match imu.id() {
            Ok(sh5001::CHIP_ID) => break,
            other => {
                if tries == 0 || tries == 10 {
                    log!(30, tries, "sh5001 missing {:?}", other.ok());
                }
                tries += 1;
                Timer::after_secs(1).await;
                imu = Sh5001::new();
            }
        }
    }
    if imu.configure().is_err() {
        log!(30, 1, "sh5001 configure failed");
    }
    let (mut attitude, mut bias, mut steps, mut motion) = (Attitude::new(), Bias::new(), Steps::new(), Motion::new());
    // With the magnetic field: the rotation vector and orientation.
    let mut compass = Attitude::new();
    let mut compass_aligned = false;
    let mut orientation = 0u8;
    let mut chop = Chop::new();
    let mut reported_steps = u32::MAX;
    let mut counter_was_on = false;
    let mut warm_until = 0u64;
    let mut last_sample: Option<u64> = None;
    loop {
        for t in CONTINUOUS.iter().chain(EVENTS.iter()) {
            if hub::take_flush(*t) {
                hub::send_data(*t, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        let period = CONTINUOUS
            .iter()
            .map(|t| hub::period(*t))
            .chain(EVENTS.iter().map(|t| if on(*t) { EVENT_PERIOD_NS } else { 0 }))
            .filter(|p| *p != 0)
            .min();
        let Some(period) = period else {
            last_sample = None;
            hub::CHANGED[hub::group::IMU].wait().await;
            continue;
        };
        select(Timer::after(Duration::from_nanos(u64::from(period))), hub::CHANGED[hub::group::IMU].wait()).await;
        let Ok(sample) = imu.sample() else {
            log!(30, 2, "sh5001 read failed");
            continue;
        };
        let now = hub::now_ns();
        // After a pause the attitude is stale: start again from gravity.
        let restarted = last_sample.is_none_or(|t| now - t > 500_000_000);
        let dt = last_sample.map_or(period as f32 * 1e-9, |t| ((now - t) as f32 * 1e-9).min(0.5));
        last_sample = Some(now);

        let acc = sample.acc.map(|c| sh5001::acc_milli_si(c) as f32 / 1000.0);
        let raw_gyro = sample.gyro.map(|c| sh5001::gyro_milli_si(c) as f32 / 1000.0);
        let acc_deviation = libm::fabsf(libm::sqrtf(acc.iter().map(|c| c * c).sum()) - 9.806_65);
        bias.update(raw_gyro, acc_deviation);
        let gyro = bias.correct(raw_gyro);
        if restarted {
            attitude.align(acc);
            compass_aligned = false;
        } else {
            attitude.update(gyro, acc, dt);
        }
        let field = super::magnetic::latest(now, FIELD_MAX_AGE_NS);
        let wants_compass = on(sensor::ROTATION_VECTOR) || on(sensor::ORIENTATION);
        if wants_compass {
            match (compass_aligned, field) {
                (false, Some(f)) => {
                    compass.align_with_field(acc, f);
                    compass_aligned = true;
                }
                (false, None) => {}
                (true, f) => compass.update_with_field(gyro, acc, f, dt),
            }
        } else {
            compass_aligned = false;
        }
        let gravity = attitude.gravity();
        let linear = [acc[0] - gravity[0], acc[1] - gravity[1], acc[2] - gravity[2]];

        if on(sensor::ACCELEROMETER) {
            let v = milli(acc);
            send(sensor::ACCELEROMETER, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::ACCELEROMETER_UNCALIBRATED) {
            let v = milli(acc);
            send(sensor::ACCELEROMETER_UNCALIBRATED, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::GYROSCOPE) {
            let v = milli(gyro);
            send(sensor::GYROSCOPE, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::GYROSCOPE_UNCALIBRATED) {
            let (v, b) = (milli(raw_gyro), milli(bias.bias));
            send(sensor::GYROSCOPE_UNCALIBRATED, now, [v[0], v[1], v[2], b[0], b[1], b[2]]).await;
        }
        if on(sensor::GRAVITY) {
            let v = milli(gravity);
            send(sensor::GRAVITY, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::LINEAR_ACCELERATION) {
            let v = milli(linear);
            send(sensor::LINEAR_ACCELERATION, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::GAME_ROTATION_VECTOR) {
            // Android's order: x, y, z, w.
            let q = attitude.q.map(|c| (c * QUATERNION_GAIN as f32) as i32);
            send(sensor::GAME_ROTATION_VECTOR, now, [q[1], q[2], q[3], q[0], 0, 0]).await;
        }

        if compass_aligned && on(sensor::ROTATION_VECTOR) {
            let q = compass.q.map(|c| (c * QUATERNION_GAIN as f32) as i32);
            // Android's order, then the heading accuracy (radians; unknown).
            send(sensor::ROTATION_VECTOR, now, [q[1], q[2], q[3], q[0], -1, 0]).await;
        }
        if compass_aligned && on(sensor::ORIENTATION) {
            let v = milli(fusion::azimuth_pitch_roll(compass.q));
            send(sensor::ORIENTATION, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if on(sensor::GEOMAGNETIC_ROTATION_VECTOR) {
            if let Some(q) = field.and_then(|f| fusion::geomagnetic(acc, f)) {
                let q = q.map(|c| (c * QUATERNION_GAIN as f32) as i32);
                send(sensor::GEOMAGNETIC_ROTATION_VECTOR, now, [q[1], q[2], q[3], q[0], -1, 0]).await;
            }
        }

        if restarted {
            warm_until = now + 1_000_000_000;
        }
        // The filters settle for a second after a start; no steps meanwhile.
        let stepped = now > warm_until && steps.update(linear, now);
        if stepped && on(sensor::STEP_DETECTOR) {
            send(sensor::STEP_DETECTOR, now, [1, 0, 0, 0, 0, 0]).await;
        }
        // A counter reports when it changes, and when it is switched on.
        let counter_on = on(sensor::STEP_COUNTER);
        if counter_on && !counter_was_on {
            reported_steps = u32::MAX;
        }
        counter_was_on = counter_on;
        if counter_on && steps.count != reported_steps {
            reported_steps = steps.count;
            send(sensor::STEP_COUNTER, now, [steps.count as i32, 0, 0, 0, 0, 0]).await;
        }
        if now > warm_until && chop.update(linear, now) && on(sensor::WAKE_GESTURE) {
            // Reported as a wake-up event: the mailbox interrupt wakes Linux.
            send(sensor::WAKE_GESTURE, now, [hub::gesture::DOUBLE_CHOP, 0, 0, 0, 0, 0]).await;
            log!(33, 0, "double chop");
        }
        let new_orientation = fusion::orientation(gravity, orientation);
        if on(sensor::DEVICE_ORIENTATION) && new_orientation != orientation {
            send(sensor::DEVICE_ORIENTATION, now, [i32::from(new_orientation), 0, 0, 0, 0, 0]).await;
        }
        orientation = new_orientation;
        if motion.update(linear, now) {
            // One-shot sensors: report once, then the kernel enables them again.
            let one_shot = if motion.moving { sensor::MOTION_DETECT } else { sensor::STATIONARY_DETECT };
            if on(one_shot) {
                send(one_shot, now, [1, 0, 0, 0, 0, 0]).await;
                hub::PERIOD_NS[usize::from(one_shot)].store(0, Ordering::Relaxed);
            }
        }
        if on(sensor::SIGNIFICANT_MOTION) && motion.moving && steps.count >= 5 && now > motion.since_ns + 2_000_000_000 {
            send(sensor::SIGNIFICANT_MOTION, now, [1, 0, 0, 0, 0, 0]).await;
            hub::PERIOD_NS[usize::from(sensor::SIGNIFICANT_MOTION)].store(0, Ordering::Relaxed);
        }
    }
}
