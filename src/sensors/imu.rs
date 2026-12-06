//! Sampling the SH5001 for the kernel, and the virtual sensors computed from
//! it: at the fastest rate any enabled sensor asks for (50 Hz for event
//! sensors alone), into the data ring.

use core::sync::atomic::Ordering;

use embassy_time::{Duration, Timer};

use super::sh5001::{self, Sh5001};
use crate::calibration;
use crate::fusion::{self, Attitude, Bias, Chop, Motion, Steps, Tilt};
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
const EVENTS: [u8; 9] = [
    sensor::FREEFALL,
    sensor::TILT_DETECTOR,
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
/// Watches ended by a change of sensors, after which stillness was kept.
pub static WATCH_KEPT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Why the hub last did not watch, for the log: bit 0 FIFO on, 1 only events,
/// 2 still, 3 still long enough, 4 past the hold.
pub static WATCH_STATE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Sensors served by the SH5001's own detectors.
const DETECTORS: [u8; 2] = [sensor::GLANCE_GESTURE, sensor::FLAT];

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
            // On a fixed schedule, so that the rate averages what was asked
            // (re-basing on each frame's time drifted to 47 a second for 50);
            // after a gap, start the schedule again.
            *last = if *last != 0 && now < *last + 2 * period { *last + period } else { now };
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

/// The detectors the enabled sensors want from the SH5001.
fn detectors_wanted() -> u16 {
    let mut mask = 0;
    if on(sensor::GLANCE_GESTURE) {
        mask |= sh5001::int::DOUBLE_TAP | sh5001::int::SINGLE_TAP | sh5001::int::TAP;
    }
    if on(sensor::FREEFALL) {
        mask |= sh5001::int::FREE_FALL;
    }
    // While flat it repeats about twice a second: off until the phone is
    // found not flat (`check_flat`).
    if on(sensor::FLAT) && !FLAT_STATE.load(Ordering::Relaxed) {
        mask |= sh5001::int::FLAT;
    }
    mask
}

enum Woke {
    Timer,
    Changed,
    Interrupt,
}

/// Wait for the next read (`interval`, if any), a change of the enabled
/// sensors, or (`interrupt`) the SH5001's interrupt.
async fn wait(interval: Option<u64>, interrupt: bool) -> Woke {
    use embassy_futures::select::{Either3, select3};
    let timer = async {
        match interval {
            Some(ns) => Timer::after(Duration::from_nanos(ns)).await,
            None => core::future::pending().await,
        }
    };
    let eint = async {
        if interrupt {
            crate::eint::wait(IMU_EINT).await
        } else {
            core::future::pending().await
        }
    };
    match select3(timer, hub::CHANGED[hub::group::IMU].wait(), eint).await {
        Either3::First(_) => Woke::Timer,
        Either3::Second(_) => Woke::Changed,
        Either3::Third(_) => Woke::Interrupt,
    }
}

/// Detector events reported, for the log.
/// Diagnostics: loop turns, and where the loop last was.
/// Chip-ID reads that failed, and the last value read (0x100: an error).
pub static ID_TRIES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static LAST_ID: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static TURNS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static AT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static DETECTED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Every detector status bit seen, for the log.
pub static FIRED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// A fall reported and not yet over (|a| back above `LANDED`).
static FALLING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Free fall in software: |a| under 0.3 g for 80 ms; over once above 0.7 g.
const FALL_BELOW: f32 = 0.3 * 9.806_65;
const FALL_NS: u64 = 80_000_000;
const LANDED: f32 = 0.7 * 9.806_65;

/// Experiment: tap timings (duration, quiet, in ms) tried 30 s each from the
/// first tap, and what each gave.
use core::sync::atomic::AtomicU32;
const TAP_SWEEP: bool = false;
const SWEEP: [(u8, u8); 6] = [(100, 20), (50, 20), (100, 80), (200, 20), (50, 80), (150, 150)];
static SWEEP_START_MS: AtomicU32 = AtomicU32::new(0);
static SWEEP_SLOT: AtomicU32 = AtomicU32::new(0);
pub static SWEEP_SINGLES: [AtomicU32; 6] = [const { AtomicU32::new(0) }; 6];
pub static SWEEP_PAIRS: [AtomicU32; 6] = [const { AtomicU32::new(0) }; 6];
pub static SWEEP_CHIP_DOUBLES: [AtomicU32; 6] = [const { AtomicU32::new(0) }; 6];

/// When the last single tap was, in ms (wrapping).
static LAST_TAP_MS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Whether the phone was last reported flat, and when the flat detector last
/// fired: it repeats while the phone lies flat, and says nothing when it stops.
static FLAT_STATE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// In milliseconds (wrapping): no 64-bit atomics on this core.
static FLAT_AT_MS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
const FLAT_QUIET_MS: u32 = 2_000;
const FLAT_CHECK_NS: u64 = 2_000_000_000;

async fn report_flat(flat: bool, now: u64) {
    if FLAT_STATE.swap(flat, Ordering::Relaxed) != flat {
        DETECTED.fetch_add(1, Ordering::Relaxed);
        send(sensor::FLAT, now, [i32::from(flat), 0, 0, 0, 0, 0]).await;
    }
}

/// While the phone was flat: once the detector has been quiet a while, check
/// whether it still is.
async fn check_flat(imu: &mut Sh5001) {
    let now = hub::now_ns();
    let now_ms = (now / 1_000_000) as u32;
    if on(sensor::FLAT)
        && FLAT_STATE.load(Ordering::Relaxed)
        && now_ms.wrapping_sub(FLAT_AT_MS.load(Ordering::Relaxed)) > FLAT_QUIET_MS
    {
        // Hysteresis against the chip's own (unknown, wider) flat angle: no
        // longer flat once tilted past about 45°.
        let flat = imu.sample().is_ok_and(|v| i32::from(v.acc[2]).abs() > sh5001::ACC_COUNTS_PER_G * 70 / 100);
        FLAT_AT_MS.store(now_ms, Ordering::Relaxed);
        report_flat(flat, now).await;
    }
}

/// Report what the SH5001's detectors saw; returns the interrupts that fired.
async fn serve_detectors(imu: &mut Sh5001) -> u16 {
    let detail = imu.take_interrupts_detail().unwrap_or(0);
    let fired = detail as u16;
    FIRED.fetch_or(u32::from(fired), Ordering::Relaxed);
    crate::eint::rearm(IMU_EINT);
    let now = hub::now_ns();
    if fired & (sh5001::int::SINGLE_TAP | sh5001::int::DOUBLE_TAP | sh5001::int::TAP) != 0 {
        crate::log!(40, detail, "tap {:x} at {}", detail, (now / 1_000_000) as u32);
    }
    // Experiment: from the first tap on, a new tap timing every 30 s.
    let slot = if TAP_SWEEP && fired & (sh5001::int::SINGLE_TAP | sh5001::int::DOUBLE_TAP) != 0 {
        let now_ms = (now / 1_000_000) as u32;
        let start = match SWEEP_START_MS.load(Ordering::Relaxed) {
            0 => {
                SWEEP_START_MS.store(now_ms, Ordering::Relaxed);
                now_ms
            }
            t => t,
        };
        let slot = ((now_ms.wrapping_sub(start) / 30_000) as usize).min(SWEEP.len() - 1);
        if SWEEP_SLOT.swap(slot as u32, Ordering::Relaxed) != slot as u32 {
            let (duration, quiet) = SWEEP[slot];
            let _ = imu.set_tap_timing(duration, quiet);
        }
        Some(slot)
    } else {
        None
    };
    // A double tap: the chip's own, or two of its single taps 100-700 ms
    // apart (its double-tap timing has not been worked out).
    let mut double = fired & sh5001::int::DOUBLE_TAP != 0;
    if let Some(k) = slot {
        if fired & sh5001::int::SINGLE_TAP != 0 {
            SWEEP_SINGLES[k].fetch_add(1, Ordering::Relaxed);
        }
        if double {
            SWEEP_CHIP_DOUBLES[k].fetch_add(1, Ordering::Relaxed);
        }
    }
    if fired & sh5001::int::SINGLE_TAP != 0 {
        let now_ms = (now / 1_000_000) as u32;
        let gap = now_ms.wrapping_sub(LAST_TAP_MS.swap(now_ms, Ordering::Relaxed));
        if (100..700).contains(&gap) {
            double = true;
            LAST_TAP_MS.store(0, Ordering::Relaxed);
            if let Some(k) = slot {
                SWEEP_PAIRS[k].fetch_add(1, Ordering::Relaxed);
            }
        }
    }
    if double && on(sensor::GLANCE_GESTURE) {
        DETECTED.fetch_add(1, Ordering::Relaxed);
        send(sensor::GLANCE_GESTURE, now, [1, 0, 0, 0, 0, 0]).await;
    }
    if fired & sh5001::int::FREE_FALL != 0 && on(sensor::FREEFALL) && !FALLING.swap(true, Ordering::Relaxed) {
        DETECTED.fetch_add(1, Ordering::Relaxed);
        send(sensor::FREEFALL, now, [1, 0, 0, 0, 0, 0]).await;
    }
    if fired & sh5001::int::FLAT != 0 && on(sensor::FLAT) {
        FLAT_AT_MS.store((now / 1_000_000) as u32, Ordering::Relaxed);
        report_flat(true, now).await;
    }
    fired
}

/// Measure a factory calibration (see `calibration`): the mean of 64 samples
/// over about a third of a second, lying flat and still; applied at once and
/// reported to the kernel, which keeps it.
async fn measure_calibration(imu: &mut Sh5001, t: u8) {
    let mut sum = [0i64; 3];
    let mut n = 0i64;
    for _ in 0..64 {
        if let Ok(v) = imu.sample() {
            for k in 0..3 {
                sum[k] += i64::from(if t == sensor::ACCELEROMETER {
                    sh5001::acc_milli_si(v.acc[k])
                } else {
                    sh5001::gyro_milli_si(v.gyro[k])
                });
            }
            n += 1;
        }
        Timer::after_millis(5).await;
    }
    if n == 0 {
        return;
    }
    let mean = sum.map(|s| (s / n) as i32);
    let cali = if t == sensor::ACCELEROMETER { [mean[0], mean[1], mean[2] - 9807] } else { mean };
    let store = if t == sensor::ACCELEROMETER { &calibration::ACC } else { &calibration::GYRO };
    for k in 0..3 {
        store[k].store(cali[k], Ordering::Relaxed);
    }
    calibration::MEASURED.fetch_add(1, Ordering::Relaxed);
    hub::send_data(t, action::CALI, hub::now_ns(), [cali[0], cali[1], cali[2], 0, 0, 0]).await;
}

/// The soft reset of Senodia's `SH5001_ModuleReset`.
async fn module_reset(imu: &mut Sh5001) -> Result<(), crate::spi::Error> {
    // Soft reset.
    imu.write(0x2b, 0x01)?;
    imu.write(0x00, 0x73)?;
    Timer::after_millis(50).await;
    let _ = imu.select_page(false);
    // Only the soft reset: it returns the chip to its state at power-up, in
    // which this firmware was always tried. The reference's further steps
    // changed the readings: after its "CVA reset" (0xde toggled, 0x12 into
    // 0xcd-0xcf) the gyroscope read about 115 °/s lying still, and after its
    // drive start and ADC reset (0x2b, 0xd8, 0x30) the accelerometer read
    // 10.8 m/s² lying flat instead of 10.1.
    // Then the reference's normal power mode, as MediaTek's firmware leaves
    // the chip: without it, after the reset, the tap engine reported about one
    // tap in thirty. The table depends on the chip's oscillator (0xda bits
    // 0-2 all set: "O2"; else "O1", and those bits are then set, as the
    // reference's `SH5001_OSC_FREQ` does).
    let mut da = [0u8];
    imu.read(0xda, &mut da)?;
    let o1 = da[0] & 0x07 != 0x07;
    if o1 {
        imu.write(0xda, da[0] | 0x07)?;
    }
    const NORMAL_O1: [(u8, u8); 11] = [
        (0x30, 0x08), (0x20, 0x23), (0x2b, 0x00), (0xbd, 0x0c), (0xd9, 0x99), (0xd1, 0x68),
        (0xd4, 0x00), (0xd5, 0x00), (0xd6, 0x01), (0xd7, 0x50), (0xd8, 0x00),
    ];
    const NORMAL_O2: [(u8, u8); 14] = [
        (0x20, 0x27), (0x30, 0x08), (0x2b, 0x00), (0xbd, 0x0c), (0xd1, 0x68), (0xd4, 0x00), (0xd5, 0x00),
        (0xd6, 0x01), (0xd7, 0x50), (0xd8, 0x00), (0xd9, 0x99), (0x69, 0x0c), (0x74, 0x0c), (0x80, 0x0c),
    ];
    for (reg, value) in if o1 { &NORMAL_O1[..] } else { &NORMAL_O2[..] } {
        imu.write(*reg, *value)?;
    }
    OSCILLATOR_O1.store(o1, Ordering::Relaxed);
    Timer::after_millis(200).await;
    MODULE_RESETS.fetch_add(1, Ordering::Relaxed);
    Ok(())
}

/// Whether the chip is Senodia's "O1" variant (see `module_reset`).
pub static OSCILLATOR_O1: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Module resets done (see `module_reset`).
pub static MODULE_RESETS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[embassy_executor::task]
pub async fn run() {
    while !clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        Timer::after_millis(100).await;
    }
    let mut imu = Sh5001::new();
    // After a reset the chip may need a moment: keep trying.
    let mut tries = 0u32;
    loop {
        // Back to the lower page, wherever the last firmware left it.
        let _ = imu.select_page(false);
        match imu.id() {
            Ok(sh5001::CHIP_ID) => break,
            other => {
                let id = other.as_ref().map_or(0x100, |v| u32::from(*v));
                if tries == 0 || tries == 10 {
                    log!(30, tries, "sh5001 missing {:?}", other.ok());
                }
                tries += 1;
                ID_TRIES.store(tries, Ordering::Relaxed);
                LAST_ID.store(id, Ordering::Relaxed);
                Timer::after_secs(1).await;
                imu = Sh5001::new();
            }
        }
    }
    // The chip stays powered through our resets and the phone's reboots, so
    // whatever the last firmware set survives: MediaTek's switches it between
    // power modes through registers from 0x80 up, and after one of its runs
    // the tap engine reported nothing. Reset it as Senodia's reference driver
    // does (`SH5001_ModuleReset`) before configuring it.
    if module_reset(&mut imu).await.is_err() {
        log!(30, 2, "sh5001 reset failed");
    }
    if imu.configure().is_err() || imu.detectors_init().is_err() {
        log!(30, 1, "sh5001 configure failed");
    }
    // The detectors armed, and whether EINT 2 is taken.
    let mut armed = 0u16;
    let (mut attitude, mut bias, mut steps, mut motion) = (Attitude::new(), Bias::new(), Steps::new(), Motion::new());
    // With the magnetic field: the rotation vector and orientation.
    let mut compass = Attitude::new();
    let mut compass_aligned = false;
    let mut orientation = 0u8;
    let mut chop = Chop::new();
    let mut tilt = Tilt::new();
    let mut tilt_was_on = false;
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
    // The next frame continues from before a watch (see `restarted`).
    let mut bridge = false;
    // Since when |a| has been under FALL_BELOW.
    let mut fall_since: Option<u64> = None;
    let mut last_frame_t = 0u64;
    let mut pace = Pace { last: [0; sensor::COUNT], half_frame_ns: (NOMINAL_FRAME_NS / 2.0) as u64 };
    loop {
        for t in CONTINUOUS.iter().chain(EVENTS.iter()).chain(DETECTORS.iter()) {
            if hub::take_flush(*t) {
                hub::send_data(*t, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        TURNS.fetch_add(1, Ordering::Relaxed);
        for t in [sensor::ACCELEROMETER, sensor::GYROSCOPE] {
            if calibration::take(t) {
                measure_calibration(&mut imu, t).await;
            }
        }
        let wanted = detectors_wanted();
        if wanted != armed {
            let _ = imu.set_fast(wanted & sh5001::int::DOUBLE_TAP != 0);
        }
        if wanted != armed && imu.set_interrupts(wanted).is_ok() {
            if wanted != 0 && armed == 0 {
                crate::eint::enable(IMU_EINT, true);
            } else if wanted == 0 {
                crate::eint::disable(IMU_EINT);
            }
            armed = wanted;
        }
        let Some(interval) = batch_interval() else {
            // Nothing wants the IMU's data: stop recording, forget the attitude.
            if fifo_on {
                let _ = imu.fifo_stop();
                fifo_on = false;
            }
            last_sample = None;
            pace.last = [0; sensor::COUNT];
            let flat_check = (on(sensor::FLAT) && FLAT_STATE.load(Ordering::Relaxed)).then_some(FLAT_CHECK_NS);
            if let Woke::Interrupt = wait(flat_check, armed != 0).await {
                serve_detectors(&mut imu).await;
            }
            check_flat(&mut imu).await;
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
            // The tap engine and the activity detector do not get on: with
            // the activity interrupt armed for watching, taps went from about
            // ten in ten to one in thirty. While taps are wanted, stream.
            && !on(sensor::GLANCE_GESTURE)
            && imu.set_interrupts(armed | sh5001::int::ACTIVITY).is_ok()
        {
            WATCHES.fetch_add(1, Ordering::Relaxed);
            if armed == 0 {
                crate::eint::enable(IMU_EINT, true);
            }
            let mut moved = false;
            loop {
                let flat_check = (on(sensor::FLAT) && FLAT_STATE.load(Ordering::Relaxed)).then_some(FLAT_CHECK_NS);
                match wait(flat_check, true).await {
                    Woke::Timer => {
                        check_flat(&mut imu).await;
                        continue;
                    }
                    Woke::Interrupt => {
                        if serve_detectors(&mut imu).await & sh5001::int::ACTIVITY != 0 {
                            WOKEN.fetch_add(1, Ordering::Relaxed);
                            moved = true;
                            break;
                        }
                    }
                    _ => break,
                }
            }
            let _ = imu.set_interrupts(armed);
            if armed == 0 {
                crate::eint::disable(IMU_EINT);
            }
            // After motion, stream a while before watching again. After a
            // change of sensors the phone is as still as it was: a poller
            // that switches the accelerometer every 0.7 s (iio-sensor-proxy)
            // otherwise kept the hub streaming for good (97.2 % on the sleep
            // clock instead of 99.4 %).
            if moved {
                watch_after = hub::now_ns() + WATCH_HOLD_NS;
                still_since = None;
            } else {
                WATCH_KEPT.fetch_add(1, Ordering::Relaxed);
                // Nothing moved, so the FIFO holds only stillness: start it
                // afresh rather than read and filter its 0.77 s of frames,
                // which cost the hub 2 % of its sleep at a poll every 0.7 s.
                let _ = imu.fifo_start();
            }
            // After motion the FIFO has overflowed: its frames are the last
            // 0.77 s, and they hold the motion that woke us.
            last_read = None;
            bridge = last_sample.is_some();
            continue;
        }
        if !fifo_on {
            if imu.fifo_start().is_err() {
                log!(30, 3, "sh5001 fifo start failed");
            }

            fifo_on = true;
            last_read = None;
        }
        if let Woke::Interrupt = wait(Some(interval), armed != 0).await {
            serve_detectors(&mut imu).await;
        }
        check_flat(&mut imu).await;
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
            // Not after watching, though: the phone lay still meanwhile (or the
            // activity detector would have woken us), so the attitude holds,
            // and the motion that woke us is in these very frames: a warm-up
            // would throw away the chop or step that woke the hub.
            let restarted = !bridge && last_sample.is_none_or(|t| now - t > 500_000_000);
            let dt = if bridge {
                frame_ns * 1e-9
            } else {
                last_sample.map_or(frame_ns * 1e-9, |t| ((now - t) as f32 * 1e-9).min(0.5))
            };
            bridge = false;
            last_sample = Some(now);

            // Factory calibration first: Android's uncalibrated sensors keep it.
            let acc = core::array::from_fn::<f32, 3, _>(|k| {
                (sh5001::acc_milli_si(sample.acc[k]) - calibration::ACC[k].load(Ordering::Relaxed)) as f32 / 1000.0
            });
            let raw_gyro = core::array::from_fn::<f32, 3, _>(|k| {
                (sh5001::gyro_milli_si(sample.gyro[k]) - calibration::GYRO[k].load(Ordering::Relaxed)) as f32 / 1000.0
            });
            let acc_norm = libm::sqrtf(acc.iter().map(|c| c * c).sum());
            let acc_deviation = libm::fabsf(acc_norm - 9.806_65);
            if acc_norm < FALL_BELOW {
                let since = *fall_since.get_or_insert(now);
                if now > since + FALL_NS && on(sensor::FREEFALL) && !FALLING.swap(true, Ordering::Relaxed) {
                    DETECTED.fetch_add(1, Ordering::Relaxed);
                    send(sensor::FREEFALL, now, [1, 0, 0, 0, 0, 0]).await;
                }
            } else {
                fall_since = None;
                if acc_norm > LANDED {
                    FALLING.store(false, Ordering::Relaxed);
                }
            }
            if on(sensor::TILT_DETECTOR) {
                if !tilt_was_on {
                    tilt.reset();
                } else if restarted {
                    tilt.restart(now);
                }
                if tilt.update(acc, now) {
                    DETECTED.fetch_add(1, Ordering::Relaxed);
                    send(sensor::TILT_DETECTOR, now, [1, 0, 0, 0, 0, 0]).await;
                }
            }
            tilt_was_on = on(sensor::TILT_DETECTOR);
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
