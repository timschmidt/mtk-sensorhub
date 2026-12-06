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
/// The SH5001's INT0 reaches the SCP as external interrupt 2 (MediaTek's
/// "eint_num" for it, and tested).
const IMU_EINT: usize = 2;
/// The activity threshold, in counts of 1.95 mg: about 80 mg.
const WATCH_THRESHOLD: u16 = 40;
/// The largest spread of |acceleration| in a batch that still counts as
/// lying still, in m/s² (about 30 mg).
const STILL_SPREAD: f32 = 0.3;
/// How long the phone must have been still before the hub stops reading.
const STILL_BEFORE_WATCH_NS: u64 = 2_000_000_000;
/// After the IMU wakes the hub, how long it reads before watching again.
const WATCH_HOLD_NS: u64 = 5_000_000_000;
/// Times the hub watched, and times the IMU woke it.
pub static WATCHES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static WOKEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Why the hub last did not watch, for the log: bit 0 FIFO on, 1 only events,
/// 2 still, 3 still long enough, 4 past the hold.
pub static WATCH_STATE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Whether only event sensors are on: they report nothing while the phone is
/// still, so the hub may stop reading the IMU and let its activity detector
/// wake it. The FIFO keeps the last 0.77 s meanwhile, so the motion that wakes
/// the hub (a chop, a first step) is still read in full.
fn only_events() -> bool {
    !CONTINUOUS.iter().any(|t| on(*t)) && EVENTS.iter().any(|t| on(*t))
}

/// How long event sensors alone let samples wait in the IMU's FIFO before the
/// hub reads them: a gesture or a step is reported at most this late.
const EVENT_BATCH_NS: u64 = 200_000_000;
/// The longest the FIFO is left to fill: it holds 85 frames, 0.77 s at 110 Hz.
const MAX_BATCH_NS: u64 = 400_000_000;
/// The shortest wait between FIFO reads.
const MIN_BATCH_NS: u64 = 10_000_000;
/// The IMU's output rate on this phone, measured: 110 Hz (Senodia's "125 Hz"
/// on its slower oscillator). Refined from the frames counted.
const NOMINAL_FRAME_NS: f32 = 1e9 / 110.0;

/// How long the hub may wait between FIFO reads: the shortest of what the
/// enabled sensors allow (their period, or their batching latency if longer).
fn batch_interval() -> Option<u64> {
    let continuous = CONTINUOUS.iter().filter(|t| on(**t)).map(|t| {
        let latency = u64::from(hub::LATENCY_NS[usize::from(*t)].load(Ordering::Relaxed));
        u64::from(hub::period(*t)).max(latency)
    });
    let events = EVENTS.iter().any(|t| on(*t)).then_some(EVENT_BATCH_NS);
    continuous.chain(events).min().map(|i| i.clamp(MIN_BATCH_NS, MAX_BATCH_NS))
}

/// When each continuous sensor last reported: frames come at the IMU's rate,
/// sensors report at theirs.
struct Pace {
    last: [u64; sensor::COUNT],
    half_frame_ns: u64,
}

impl Pace {
    fn due(&mut self, t: u8, now: u64) -> bool {
        let period = u64::from(hub::period(t));
        if period == 0 {
            return false;
        }
        let last = &mut self.last[usize::from(t)];
        if *last == 0 || now + self.half_frame_ns >= *last + period {
            *last = now;
            return true;
        }
        false
    }
}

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
    let mut frames = [sh5001::Sample::default(); sh5001::FIFO_FRAMES];
    let mut frame_ns = NOMINAL_FRAME_NS;
    let mut fifo_on = false;
    let mut read_errors = 0u32;
    let mut last_read: Option<u64> = None;
    // Stream at first, so the motion state settles before the hub watches.
    let mut watch_after = 0u64;
    // Since when the acceleration's magnitude has stayed within STILL_SPREAD
    // across whole batches: a stillness test that needs no attitude.
    let mut still_since: Option<u64> = None;
    let mut last_frame_t = 0u64;
    let mut pace = Pace { last: [0; sensor::COUNT], half_frame_ns: (NOMINAL_FRAME_NS / 2.0) as u64 };
    loop {
        for t in CONTINUOUS.iter().chain(EVENTS.iter()) {
            if hub::take_flush(*t) {
                hub::send_data(*t, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        let Some(interval) = batch_interval() else {
            // Nothing wants the IMU: stop recording, forget the attitude.
            if fifo_on {
                let _ = imu.fifo_stop();
                fifo_on = false;
            }
            last_sample = None;
            pace.last = [0; sensor::COUNT];
            hub::CHANGED[hub::group::IMU].wait().await;
            continue;
        };
        let now = hub::now_ns();
        WATCH_STATE.store(
            u32::from(fifo_on)
                | u32::from(only_events()) << 1
                | u32::from(still_since.is_some()) << 2
                | u32::from(still_since.is_some_and(|t| now > t + STILL_BEFORE_WATCH_NS)) << 3
                | u32::from(now > watch_after) << 4,
            Ordering::Relaxed,
        );
        if fifo_on
            && only_events()
            && still_since.is_some_and(|t| now > t + STILL_BEFORE_WATCH_NS)
            && now > watch_after
            && imu.watch_motion(WATCH_THRESHOLD).is_ok()
        {
            WATCHES.fetch_add(1, Ordering::Relaxed);
            crate::eint::enable(IMU_EINT, true);
            let woke = matches!(
                select(crate::eint::wait(IMU_EINT), hub::CHANGED[hub::group::IMU].wait()).await,
                embassy_futures::select::Either::First(_)
            );
            crate::eint::disable(IMU_EINT);
            let _ = imu.unwatch_motion();
            if woke {
                WOKEN.fetch_add(1, Ordering::Relaxed);
            }
            watch_after = hub::now_ns() + WATCH_HOLD_NS;
            // The FIFO has overflowed: its frames are the last 0.77 s.
            last_read = None;
            still_since = None;
            continue;
        }
        if !fifo_on {
            if imu.fifo_start().is_err() {
                log!(30, 3, "sh5001 fifo start failed");
            }

            fifo_on = true;
            last_read = None;
        }
        select(Timer::after(Duration::from_nanos(interval)), hub::CHANGED[hub::group::IMU].wait()).await;
        // Everything the IMU recorded since the last read, oldest first.
        let n = match imu.fifo_read(&mut frames) {
            Ok(n) => n,
            Err(error) => {
                read_errors += 1;
                if read_errors <= 3 || read_errors % 100 == 0 {
                    log!(30, read_errors, "sh5001 read failed {:?} ({})", error, read_errors);
                }
                // A transfer cut short may leave the FIFO mid-frame: start it again.
                let _ = imu.fifo_start();
                last_read = None;
                continue;
            }
        };
        let read_at = hub::now_ns();
        // The IMU's clock, from frames counted over the time between reads
        // (not after an overflow, which loses frames).
        if let Some(t) = last_read
            && n > 0
            && n < sh5001::FIFO_FRAMES
        {
            let measured = (read_at - t) as f32 / n as f32;
            if measured > NOMINAL_FRAME_NS * 0.7 && measured < NOMINAL_FRAME_NS * 1.3 {
                frame_ns = 0.95 * frame_ns + 0.05 * measured;
                pace.half_frame_ns = (frame_ns / 2.0) as u64;
            }
        }
        last_read = Some(read_at);
        // Stillness, from this batch's spread of |acceleration|.
        if n > 0 {
            let (low, high) = frames[..n].iter().fold((f32::MAX, f32::MIN), |(low, high), f| {
                let a = f.acc.map(|c| sh5001::acc_milli_si(c) as f32 / 1000.0);
                let m = libm::sqrtf(a.iter().map(|c| c * c).sum());
                (low.min(m), high.max(m))
            });
            if high - low < STILL_SPREAD {
                still_since.get_or_insert(read_at);
            } else {
                still_since = None;
            }
        }
        // One notification for the whole batch.
        hub::begin_burst();
        for (i, sample) in frames[..n].iter().enumerate() {
            // The newest frame was taken just now; the others one frame apart.
            let now = (read_at - ((n - 1 - i) as f32 * frame_ns) as u64).max(last_frame_t + 1);
            last_frame_t = now;
            // After a pause the attitude is stale: start again from gravity.
            let restarted = last_sample.is_none_or(|t| now - t > 500_000_000);
            let dt = last_sample.map_or(frame_ns * 1e-9, |t| ((now - t) as f32 * 1e-9).min(0.5));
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

            if pace.due(sensor::ACCELEROMETER, now) {
                let v = milli(acc);
                send(sensor::ACCELEROMETER, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::ACCELEROMETER_UNCALIBRATED, now) {
                let v = milli(acc);
                send(sensor::ACCELEROMETER_UNCALIBRATED, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::GYROSCOPE, now) {
                let v = milli(gyro);
                send(sensor::GYROSCOPE, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::GYROSCOPE_UNCALIBRATED, now) {
                let (v, b) = (milli(raw_gyro), milli(bias.bias));
                send(sensor::GYROSCOPE_UNCALIBRATED, now, [v[0], v[1], v[2], b[0], b[1], b[2]]).await;
            }
            if pace.due(sensor::GRAVITY, now) {
                let v = milli(gravity);
                send(sensor::GRAVITY, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::LINEAR_ACCELERATION, now) {
                let v = milli(linear);
                send(sensor::LINEAR_ACCELERATION, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::GAME_ROTATION_VECTOR, now) {
                // Android's order: x, y, z, w.
                let q = attitude.q.map(|c| (c * QUATERNION_GAIN as f32) as i32);
                send(sensor::GAME_ROTATION_VECTOR, now, [q[1], q[2], q[3], q[0], 0, 0]).await;
            }

            if compass_aligned && pace.due(sensor::ROTATION_VECTOR, now) {
                let q = compass.q.map(|c| (c * QUATERNION_GAIN as f32) as i32);
                // Android's order, then the heading accuracy (radians; unknown).
                send(sensor::ROTATION_VECTOR, now, [q[1], q[2], q[3], q[0], -1, 0]).await;
            }
            if compass_aligned && pace.due(sensor::ORIENTATION, now) {
                let v = milli(fusion::azimuth_pitch_roll(compass.q));
                send(sensor::ORIENTATION, now, [v[0], v[1], v[2], 0, 0, 0]).await;
            }
            if pace.due(sensor::GEOMAGNETIC_ROTATION_VECTOR, now) {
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
            if on(sensor::SIGNIFICANT_MOTION)
                && motion.moving
                && steps.count >= 5
                && now > motion.since_ns + 2_000_000_000
            {
                send(sensor::SIGNIFICANT_MOTION, now, [1, 0, 0, 0, 0, 0]).await;
                hub::PERIOD_NS[usize::from(sensor::SIGNIFICANT_MOTION)].store(0, Ordering::Relaxed);
            }
        }
        hub::end_burst().await;
    }
}
