//! Factory calibration, as MediaTek's firmware takes and gives it (measured
//! against it through `/dev/hf_manager`; see docs/HARDWARE.md, "Calibration"):
//!
//! - `CONFIG` sets it. Accelerometer: bias (3 words, unused) and calibration (3),
//!   subtracted from the data, in mm/s². Gyroscope: bias (3) and calibration
//!   (3), both subtracted, then temperature (6, kept). Magnetometer: bias (3)
//!   and calibration (6), kept only. Light: one word c, lux × 500 / c (the
//!   counts at gain 256 under 500 lux), 0 for none. Proximity: the near and far
//!   thresholds.
//! - `CALI` measures it, applies it at once and reports it (`CALI_ACTION`):
//!   the accelerometer's mean minus (0, 0, g), lying flat; the gyroscope's
//!   mean, lying still; the light's raw reading; the proximity's thresholds.
//! - `SELF_TEST` reports 0 for a sensor that works (`TEST_ACTION`).
//!
//! The kernel keeps what `CONFIG` and `CALI_ACTION` carried and sends it again
//! after the hub restarts.

use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering};

use crate::hub::sensor;

const ZERO: AtomicI32 = AtomicI32::new(0);
/// Accelerometer calibration, mm/s².
pub static ACC: [AtomicI32; 3] = [ZERO; 3];
/// Gyroscope bias plus calibration, in the data's units.
pub static GYRO: [AtomicI32; 3] = [ZERO; 3];
/// Light: the reading under 500 lux, in counts at gain 256 (0: none), as
/// MediaTek's firmware keeps it.
pub static LIGHT: AtomicI32 = AtomicI32::new(0);
/// Proximity thresholds, in counts: near above, far again below. MediaTek's
/// defaults until the reading at rest is known (see `sensors::light`).
pub static NEAR: AtomicI32 = AtomicI32::new(14200);
pub static FAR: AtomicI32 = AtomicI32::new(13700);
/// The magnetometer's calibration, kept for the kernel as MediaTek's does.
pub static MAG: [AtomicI32; 9] = [ZERO; 9];

/// `CALI` requests waiting for the sensor's task, by sensor type bit.
pub static REQUESTED: AtomicU32 = AtomicU32::new(0);
/// Calibrations measured and configurations taken, for the status log.
pub static MEASURED: AtomicU32 = AtomicU32::new(0);
pub static CONFIGURED: AtomicU32 = AtomicU32::new(0);
pub static LAST_TYPE: AtomicU8 = AtomicU8::new(0);

fn word(data: &[u8], i: usize) -> i32 {
    let o = 4 * i;
    if o + 4 > data.len() {
        return 0;
    }
    i32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]])
}

/// Take a `CONFIG`; false if the sensor takes none.
pub fn configure(sensor_type: u8, data: &[u8]) -> bool {
    CONFIGURED.fetch_add(1, Ordering::Relaxed);
    LAST_TYPE.store(sensor_type, Ordering::Relaxed);
    match sensor_type {
        sensor::ACCELEROMETER => {
            for (k, c) in ACC.iter().enumerate() {
                c.store(word(data, 3 + k), Ordering::Relaxed);
            }
        }
        sensor::GYROSCOPE => {
            for (k, c) in GYRO.iter().enumerate() {
                c.store(word(data, k).wrapping_add(word(data, 3 + k)), Ordering::Relaxed);
            }
        }
        sensor::MAGNETIC_FIELD => {
            for (k, c) in MAG.iter().enumerate() {
                c.store(word(data, k), Ordering::Relaxed);
            }
        }
        sensor::LIGHT => LIGHT.store(word(data, 0), Ordering::Relaxed),
        sensor::PROXIMITY => {
            let (near, far) = (word(data, 0), word(data, 1));
            if near > 0 && far > 0 && far <= near {
                NEAR.store(near, Ordering::Relaxed);
                FAR.store(far, Ordering::Relaxed);
            }
        }
        _ => return false,
    }
    true
}

/// Ask the sensor's task to measure its calibration.
pub fn request(sensor_type: u8) -> bool {
    match sensor_type {
        sensor::ACCELEROMETER | sensor::GYROSCOPE | sensor::LIGHT | sensor::PROXIMITY => {
            REQUESTED.fetch_or(1 << sensor_type, Ordering::Relaxed);
            true
        }
        // Accepted without an answer, as MediaTek's firmware does: its
        // calibration is made by the application processor.
        sensor::MAGNETIC_FIELD => true,
        _ => false,
    }
}

/// Whether a measurement of `sensor_type` was asked for; clears the request.
pub fn take(sensor_type: u8) -> bool {
    REQUESTED.fetch_and(!(1 << sensor_type), Ordering::Relaxed) & (1 << sensor_type) != 0
}

/// Light in lux × 1000 from counts at gain 256 (about a lux each), calibrated
/// as MediaTek's firmware does: × 500 / the counts under 500 lux.
pub fn lux(counts: i32) -> i32 {
    match LIGHT.load(Ordering::Relaxed) {
        c if c > 0 => (i64::from(counts) * 500_000 / i64::from(c)) as i32,
        _ => counts.saturating_mul(1000),
    }
}
