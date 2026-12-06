//! The magnetic field for the kernel, from the ST480: one measurement per
//! period (the chip sleeps between them), calibrated and uncalibrated.
//!
//! Calibration is the hard-iron offset only, estimated as the middle of the
//! range seen on each axis once every axis has swept a range typical of the
//! Earth's field; until then the offset is zero.

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};

use super::st480;
use crate::hub::{self, action, group, sensor};
use crate::{clock, i2c, log};

/// The latest calibrated field (nT, Android's axes) and when it was measured,
/// for the virtual sensors the IMU task computes.
pub static FIELD: critical_section::Mutex<core::cell::Cell<Option<([i32; 3], u64)>>> =
    critical_section::Mutex::new(core::cell::Cell::new(None));

/// For the status log: failed identifications, and measurements made.
pub static ID_FAILURES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static MEASUREMENTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The latest field, if measured in the last `max_age_ns`.
/// How long the last read and start took on the bus, in microseconds.
pub static BUS_US: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

pub fn latest(now_ns: u64, max_age_ns: u64) -> Option<[f32; 3]> {
    let (field, at) = critical_section::with(|cs| FIELD.borrow(cs).get())?;
    (now_ns.saturating_sub(at) <= max_age_ns).then(|| field.map(|c| c as f32))
}

/// The sweep, in nT, an axis must have seen before its offset is trusted: most
/// of the Earth's field (25-65 uT) each way.
const SWEEP_NT: i32 = 60_000;
/// Measurement time: the chip reports busy at 5 ms and ready at 10.
const MEASURE_MS: u64 = 10;

struct HardIron {
    min: [i32; 3],
    max: [i32; 3],
}

impl HardIron {
    const fn new() -> Self {
        Self { min: [i32::MAX; 3], max: [i32::MIN; 3] }
    }

    fn update(&mut self, v: [i32; 3]) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(v[i]);
            self.max[i] = self.max[i].max(v[i]);
        }
    }

    fn offset(&self) -> [i32; 3] {
        let swept = (0..3).all(|i| self.max[i].saturating_sub(self.min[i]) >= SWEEP_NT);
        if !swept {
            return [0; 3];
        }
        core::array::from_fn(|i| (self.min[i] / 2) + (self.max[i] / 2))
    }
}

#[embassy_executor::task]
pub async fn run() {
    use core::sync::atomic::Ordering;
    while !clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        Timer::after_millis(100).await;
    }
    let mut bus = i2c::I2c::new(0);
    // After a reset the chip, or the bus, may need a moment: keep trying.
    let mut tries = 0u32;
    loop {
        match st480::id(&mut bus) {
            Ok(st480::ID) => break,
            other => {
                if tries == 0 || tries == 10 {
                    log!(41, tries, "st480 missing {:x?}", other.ok());
                }
                tries += 1;
                ID_FAILURES.store(tries, core::sync::atomic::Ordering::Relaxed);
                Timer::after_secs(1).await;
                bus = i2c::I2c::new(0);
            }
        }
    }
    let _ = st480::stop(&mut bus);
    let mut hard_iron = HardIron::new();
    // Whether a measurement is under way (started, not yet read).
    let mut measuring = false;
    let mut next: Option<embassy_time::Instant> = None;
    loop {
        for kind in [sensor::MAGNETIC_FIELD, sensor::MAGNETIC_FIELD_UNCALIBRATED] {
            if hub::take_flush(kind) {
                hub::send_data(kind, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        let (calibrated, uncalibrated) =
            (hub::period(sensor::MAGNETIC_FIELD), hub::period(sensor::MAGNETIC_FIELD_UNCALIBRATED));
        let fused = [sensor::ROTATION_VECTOR, sensor::GEOMAGNETIC_ROTATION_VECTOR, sensor::ORIENTATION]
            .iter()
            .map(|t| hub::period(*t))
            .filter(|p| *p != 0)
            .min();
        let period = match [calibrated, uncalibrated].into_iter().filter(|p| *p != 0).chain(fused).min() {
            None => {
                measuring = false;
                next = None;
                critical_section::with(|cs| FIELD.borrow(cs).set(None));
                hub::CHANGED[group::MAGNETIC].wait().await;
                continue;
            }
            Some(p) => p,
        }
        // The chip's fastest useful rate: a measurement takes 10 ms.
        .max(20_000_000);
        // Pipelined: each period reads the measurement started the period
        // before and starts the next, one wake-up per sample at the rate asked
        // (a measurement takes 10 ms, under any period we use).
        if !measuring {
            if st480::start(&mut bus).is_err() {
                log!(41, 1, "st480 start failed");
            }
            measuring = true;
            Timer::after_millis(MEASURE_MS).await;
        }
        let now = hub::now_ns();
        let result = st480::read(&mut bus);
        if st480::start(&mut bus).is_err() {
            measuring = false;
        }
        BUS_US.store(((hub::now_ns() - now) / 1000) as u32, core::sync::atomic::Ordering::Relaxed);
        match result {
            Ok((status, counts)) if status & st480::STATUS_READY != 0 => {
                MEASUREMENTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                let field = st480::to_android(core::array::from_fn(|i| i32::from(counts[i]) * st480::NT_PER_COUNT[i]));
                hard_iron.update(field);
                let bias = hard_iron.offset();
                let corrected: [i32; 3] = core::array::from_fn(|i| field[i] - bias[i]);
                critical_section::with(|cs| FIELD.borrow(cs).set(Some((corrected, now))));
                // nT is uT times 1000, the hub's gain.
                if calibrated != 0 {
                    hub::send_data(sensor::MAGNETIC_FIELD, action::DATA, now, [corrected[0], corrected[1], corrected[2], 0, 0, 0]).await;
                }
                if uncalibrated != 0 {
                    hub::send_data(
                        sensor::MAGNETIC_FIELD_UNCALIBRATED,
                        action::DATA,
                        now,
                        [field[0], field[1], field[2], bias[0], bias[1], bias[2]],
                    )
                    .await;
                }
            }
            Ok((status, _)) => log!(41, 2, "st480 not ready {:x}", status),
            Err(_) => log!(41, 3, "st480 read failed"),
        }
        // On a fixed beat, not drifting by the time spent here.
        let beat = Duration::from_nanos(u64::from(period));
        let at = next.map_or(embassy_time::Instant::now() + beat, |n| (n + beat).max(embassy_time::Instant::now()));
        next = Some(at);
        select(Timer::at(at), hub::CHANGED[group::MAGNETIC].wait()).await;
    }
}
