//! Sampling the SH5001 for the kernel: at the fastest rate any enabled sensor
//! asks for, into the data ring.

use core::sync::atomic::Ordering;

use embassy_futures::select::select;
use embassy_time::{Duration, Timer};

use super::sh5001::{self, Sh5001};
use crate::hub::{self, action, sensor};
use crate::{clock, log};

#[embassy_executor::task]
pub async fn run() {
    // The clock switch moves SPI to the oscillator; wait for it.
    while !clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        Timer::after_millis(100).await;
    }
    let mut imu = Sh5001::new();
    match imu.id() {
        Ok(sh5001::CHIP_ID) => {}
        other => {
            log!(30, 0, "sh5001 missing {:?}", other.ok());
            return;
        }
    }
    if imu.configure().is_err() {
        log!(30, 1, "sh5001 configure failed");
    }
    loop {
        for (flag, kind) in [(&hub::FLUSH_ACC, sensor::ACCELEROMETER), (&hub::FLUSH_GYRO, sensor::GYROSCOPE)] {
            if flag.swap(false, Ordering::Relaxed) {
                hub::send_data(kind, action::FLUSH, hub::now_ns(), [0; 6]).await;
            }
        }
        let acc = hub::ACC_PERIOD_NS.load(Ordering::Relaxed);
        let gyro = hub::GYRO_PERIOD_NS.load(Ordering::Relaxed);
        let period = match (acc, gyro) {
            (0, 0) => {
                hub::CHANGED.wait().await;
                continue;
            }
            (0, p) | (p, 0) => p,
            (a, g) => a.min(g),
        };
        select(Timer::after(Duration::from_nanos(u64::from(period))), hub::CHANGED.wait()).await;
        let Ok(sample) = imu.sample() else {
            log!(30, 2, "sh5001 read failed");
            continue;
        };
        let now = hub::now_ns();
        if acc != 0 {
            let v = sample.acc.map(sh5001::acc_milli_si);
            hub::send_data(sensor::ACCELEROMETER, action::DATA, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
        if gyro != 0 {
            let v = sample.gyro.map(sh5001::gyro_milli_si);
            hub::send_data(sensor::GYROSCOPE, action::DATA, now, [v[0], v[1], v[2], 0, 0, 0]).await;
        }
    }
}
