//! Light and proximity for the kernel, from the STK3A.

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};

use super::stk3a;
use crate::hub::{self, action, sensor};
use crate::{clock, i2c, log};

/// Proximity counts above this are "near". Uncalibrated: at rest on a desk the
/// sensor reads about 20.
const NEAR_COUNTS: u16 = 400;
/// Android reports proximity as a distance in cm: near and far.
const FAR_CM: i32 = 5;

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
    if stk3a::init(&mut bus).is_err() {
        log!(31, 3, "stk3a init failed");
    }
    let mut state = (false, false);
    // On-change sensors, as Android has them and MediaTek's firmware reports
    // them: the last values sent, since the sensors were enabled.
    let mut last_lux: Option<i32> = None;
    let mut last_cm: Option<i32> = None;
    loop {
        for kind in [sensor::LIGHT, sensor::PROXIMITY] {
            if hub::take_flush(kind) {
                hub::send_data(kind, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        let (light, proximity) = (hub::period(sensor::LIGHT), hub::period(sensor::PROXIMITY));
        let wanted = (light != 0, proximity != 0);
        if wanted != state {
            if wanted.0 != state.0 {
                last_lux = None;
            }
            if wanted.1 != state.1 {
                last_cm = None;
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
            let lux = i32::from(reading.light) * stk3a::LUX_PER_COUNT_X1000;
            // A change of more than 2 % (or 1 lux) since the last report.
            let changed = last_lux.is_none_or(|l| (lux - l).abs() > (l.abs() / 50).max(1000));
            if changed {
                last_lux = Some(lux);
                hub::send_data(sensor::LIGHT, action::DATA, now, [lux, 0, 0, 0, 0, 0]).await;
            }
        }
        if proximity != 0 && reading.flags & stk3a::FLAG_PS_READY != 0 {
            // Near above NEAR_COUNTS, far again below 90 % of it.
            let near = match last_cm {
                Some(0) => reading.proximity > NEAR_COUNTS * 9 / 10,
                _ => reading.proximity > NEAR_COUNTS,
            };
            let cm = if near { 0 } else { FAR_CM };
            if last_cm != Some(cm) {
                last_cm = Some(cm);
                hub::send_data(sensor::PROXIMITY, action::DATA, now, [cm * hub::GAIN as i32, i32::from(reading.proximity), 0, 0, 0, 0]).await;
            }
        }
    }
}
