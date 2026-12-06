//! Light and proximity for the kernel, from the STK3A, as MediaTek's firmware
//! drives it (see `stk3a`): light at an automatic gain, proximity against
//! thresholds that follow the sensor's reading at rest.

use core::sync::atomic::Ordering;

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};

use super::stk3a;
use crate::hub::{self, action, sensor};
use crate::{calibration, clock, i2c, log};

/// Android reports proximity as a distance in cm: near and far.
const FAR_CM: i32 = 5;

/// The chip answered and took its set-up (for the self-test).
pub static WORKING: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// The light gain in use, and the proximity reading at rest ("crosstalk"),
/// for the status log.
pub static GAIN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(256);
pub static CROSSTALK: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Proximity thresholds that follow the reading at rest, as MediaTek's driver
/// keeps them: once readings have spanned 201 counts the lowest is taken as the
/// reading at rest ("ct"), and near is 2200 above it, far again 1700 above it;
/// while far, four steady readings lower than that lower it; while near, a
/// reading 6001 above it raises the thresholds once (6600, 5100).
struct Tracking {
    ct: Option<u16>,
    low: u16,
    high: u16,
    recent: [u16; 4],
    filled: usize,
    raised: bool,
}

impl Tracking {
    const fn new() -> Self {
        Tracking { ct: None, low: u16::MAX, high: 0, recent: [0; 4], filled: 0, raised: false }
    }

    fn set(ct: u16, near: u16, far: u16) {
        calibration::NEAR.store(i32::from(ct.saturating_add(near)), Ordering::Relaxed);
        calibration::FAR.store(i32::from(ct.saturating_add(far)), Ordering::Relaxed);
        CROSSTALK.store(u32::from(ct), Ordering::Relaxed);
    }

    /// Take a reading; true if the thresholds changed.
    fn update(&mut self, counts: u16, near: bool) -> bool {
        if counts == 0 {
            return false;
        }
        match self.ct {
            None => {
                self.low = self.low.min(counts);
                self.high = self.high.max(counts);
                if self.high - self.low >= 201 {
                    self.ct = Some(self.low);
                    Self::set(self.low, 2200, 1700);
                    return true;
                }
            }
            Some(ct) if !near => {
                self.recent[self.filled] = counts;
                self.filled += 1;
                if self.filled == 4 {
                    self.filled = 0;
                    let sum: u32 = self.recent.iter().map(|&c| u32::from(c)).sum();
                    let (lo, hi) = (*self.recent.iter().min().unwrap(), *self.recent.iter().max().unwrap());
                    if sum / 4 + 4 < u32::from(ct) && hi - lo < 11 {
                        self.ct = Some(hi);
                        self.raised = false;
                        Self::set(hi, 2200, 1700);
                        return true;
                    }
                }
            }
            Some(ct) => {
                if !self.raised && counts.saturating_sub(ct) >= 6001 {
                    self.raised = true;
                    Self::set(ct, 6600, 5100);
                    return true;
                }
            }
        }
        false
    }
}

fn thresholds() -> (u16, u16) {
    let clamp = |v: i32| v.clamp(0, i32::from(u16::MAX)) as u16;
    (clamp(calibration::NEAR.load(Ordering::Relaxed)), clamp(calibration::FAR.load(Ordering::Relaxed)))
}

#[embassy_executor::task]
pub async fn run() {
    while !clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        Timer::after_millis(100).await;
    }
    let mut bus = i2c::I2c::new(0);
    // After a reset the chip, or the bus, may need a moment: keep trying.
    let mut tries = 0u32;
    loop {
        match stk3a::id(&mut bus) {
            Ok(stk3a::PRODUCT_ID) => break,
            other => {
                if tries == 0 || tries == 10 {
                    log!(31, tries, "stk3a missing {:?}", other.ok());
                }
                tries += 1;
                Timer::after_secs(1).await;
                bus = i2c::I2c::new(0);
            }
        }
    }
    // The chip keeps its state through our resets: start it afresh, then set it
    // up as MediaTek's firmware does.
    let _ = stk3a::reset(&mut bus);
    Timer::after_millis(30).await;
    if stk3a::init(&mut bus).is_err() {
        log!(31, 3, "stk3a init failed");
    } else {
        WORKING.store(true, Ordering::Relaxed);
    }
    let mut gain: u16 = 256;
    let mut state = (false, false);
    let mut tracking = Tracking::new();
    // Proximity readings since it was enabled (its fast start ends after three).
    let mut proximity_readings = 0u32;
    // On-change sensors, as Android has them: the last values sent, since the
    // sensors were enabled.
    let mut last_lux: Option<i32> = None;
    let mut last_cm: Option<i32> = None;
    loop {
        for kind in [sensor::LIGHT, sensor::PROXIMITY] {
            if hub::take_flush(kind) {
                hub::send_data(kind, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        if calibration::take(sensor::PROXIMITY) {
            // Three readings at rest; the thresholds come 2200 and 1700 above the
            // highest, unless they are too high or too spread (MediaTek's checks).
            let _ = stk3a::enable(&mut bus, state.0, true);
            let mut seen = heapless_minmax();
            for _ in 0..30 {
                Timer::after_millis(110).await;
                if let Ok(r) = stk3a::read(&mut bus) {
                    if r.flags & stk3a::FLAG_PS_READY != 0 {
                        seen = (seen.0.min(r.proximity), seen.1.max(r.proximity), seen.2 + 1);
                        if seen.2 == 3 {
                            break;
                        }
                    }
                }
            }
            let (min, max, n) = seen;
            let ok = n == 3 && max <= 13000 && max - min < 41;
            let (near, far) = if ok { (i32::from(max) + 2200, i32::from(max) + 1700) } else { (0, 0) };
            if ok {
                calibration::NEAR.store(near, Ordering::Relaxed);
                calibration::FAR.store(far, Ordering::Relaxed);
                calibration::MEASURED.fetch_add(1, Ordering::Relaxed);
            }
            hub::send_data(sensor::PROXIMITY, action::CALI, hub::now_ns(), [near, far, 0, 0, 0, 0]).await;
            let _ = stk3a::enable(&mut bus, state.0, state.1);
        }
        if calibration::take(sensor::LIGHT) {
            // The gain-normalised reading becomes the calibration: it is taken
            // under 500 lux.
            let _ = stk3a::enable(&mut bus, true, state.1);
            let mut fresh = None;
            for _ in 0..10 {
                Timer::after_millis(110).await;
                if let Ok(reading) = stk3a::read(&mut bus) {
                    if reading.flags & stk3a::FLAG_ALS_READY != 0 {
                        fresh = Some(reading);
                        break;
                    }
                }
            }
            if let Some(reading) = fresh {
                let counts = i32::from(reading.light) * i32::from(256 / gain);
                if counts > 0 {
                    calibration::LIGHT.store(counts, Ordering::Relaxed);
                    calibration::MEASURED.fetch_add(1, Ordering::Relaxed);
                }
                hub::send_data(sensor::LIGHT, action::CALI, hub::now_ns(), [counts, 0, 0, 0, 0, 0]).await;
            }
            let _ = stk3a::enable(&mut bus, state.0, state.1);
            last_lux = None;
        }
        let (light, proximity) = (hub::period(sensor::LIGHT), hub::period(sensor::PROXIMITY));
        let wanted = (light != 0, proximity != 0);
        if wanted != state {
            if wanted.0 && !state.0 {
                // MediaTek's driver starts the light at gain 256 each time.
                gain = 256;
                let _ = stk3a::set_gain(&mut bus, gain);
                Timer::after_millis(30).await;
            }
            if wanted.0 != state.0 {
                last_lux = None;
            }
            if wanted.1 != state.1 {
                last_cm = None;
                proximity_readings = 0;
            }
            if stk3a::enable(&mut bus, wanted.0, wanted.1).is_err() {
                log!(31, 1, "stk3a enable failed");
            }
            state = wanted;
        }
        let period = match (light, proximity) {
            (0, 0) => {
                hub::CHANGED[hub::group::LIGHT].wait().await;
                continue;
            }
            (0, p) | (p, 0) => p,
            (a, b) => a.min(b),
        }
        // At most ten readings a second, as MediaTek's firmware delivers light.
        .max(100_000_000);
        select(Timer::after(Duration::from_nanos(u64::from(period))), hub::CHANGED[hub::group::LIGHT].wait()).await;
        let Ok(reading) = stk3a::read(&mut bus) else {
            log!(31, 2, "stk3a read failed");
            continue;
        };
        let now = hub::now_ns();
        // Only fresh results: the first integration outlasts the first poll.
        if light != 0 && reading.flags & stk3a::FLAG_ALS_READY != 0 {
            let counts = i32::from(reading.light) * i32::from(256 / gain);
            let lux = calibration::lux(counts);
            // A change of more than 2 % (or 1 lux) since the last report.
            let changed = last_lux.is_none_or(|l| (lux - l).abs() > (l.abs() / 50).max(1000));
            if changed {
                last_lux = Some(lux);
                hub::send_data(sensor::LIGHT, action::DATA, now, [lux, 0, 0, 0, 0, 0]).await;
            }
            let next = stk3a::next_gain(gain, &reading);
            if next != gain {
                gain = next;
                GAIN.store(u32::from(gain), Ordering::Relaxed);
                let _ = stk3a::set_gain(&mut bus, gain);
                Timer::after_millis(30).await;
            }
        }
        if proximity != 0 && reading.flags & stk3a::FLAG_PS_READY != 0 {
            proximity_readings += 1;
            if proximity_readings == 3 {
                let _ = stk3a::proximity_settled(&mut bus);
            }
            let counts = reading.proximity;
            let (near_at, far_below) = thresholds();
            let near = match last_cm {
                // The first reading decides alone.
                None => counts > near_at,
                Some(0) => counts >= far_below,
                Some(_) => counts > near_at,
            };
            if proximity_readings > 1 && tracking.update(counts, near) {
                let (h, l) = thresholds();
                let _ = stk3a::set_thresholds(&mut bus, h, l);
            }
            let cm = if near { 0 } else { FAR_CM };
            if last_cm != Some(cm) {
                last_cm = Some(cm);
                hub::send_data(sensor::PROXIMITY, action::DATA, now, [cm * hub::GAIN as i32, i32::from(counts), 0, 0, 0, 0]).await;
            }
        }
    }
}

/// (lowest, highest, how many) of proximity readings taken.
const fn heapless_minmax() -> (u16, u16, u32) {
    (u16::MAX, 0, 0)
}
