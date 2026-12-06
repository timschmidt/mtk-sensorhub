//! Senodia SH5001 accelerometer and gyroscope, on SPI1.
//!
//! Register map and settings from Senodia's reference driver
//! (github.com/yuk1kaza/SH5001_on_ESP32C3); no datasheet is public.

use crate::spi::{self, Spi};

pub const CHIP_ID: u8 = 0xa1;

mod reg {
    pub const ACC_X_L: u8 = 0x00;
    pub const CHIP_ID: u8 = 0x1f;
    pub const ACC_CONF0: u8 = 0x20;
    pub const ACC_CONF1: u8 = 0x21;
    pub const ACC_CONF2: u8 = 0x22;
    pub const GYRO_CONF0: u8 = 0x23;
    pub const GYRO_CONF1: u8 = 0x24;
    pub const GYRO_CONF2: u8 = 0x25;
    pub const FIFO_STA0: u8 = 0x1b;
    pub const FIFO_DATA: u8 = 0x1d;
    pub const FIFO_CONF0: u8 = 0x35;
    pub const FIFO_CONF1: u8 = 0x36;
    pub const FIFO_CONF2: u8 = 0x37;
    pub const FIFO_CONF3: u8 = 0x38;
    pub const FIFO_CONF4: u8 = 0x39;
    pub const INT_STA0: u8 = 0x16;
    pub const INT_ENABLE0: u8 = 0x40;
    pub const INT_ENABLE1: u8 = 0x41;
    pub const INT_CONF: u8 = 0x42;
    pub const ACT_INACT_CONF: u8 = 0x4d;
    pub const ACT_THRESHOLD_L: u8 = 0x54;
    pub const ACT_THRESHOLD_H: u8 = 0x55;
    pub const ACT_TIME: u8 = 0x56;
    pub const INT_PIN_MAP0: u8 = 0x66;
}

/// Bytes per FIFO frame: accelerometer then gyroscope, x, y, z, 16 bits each.
pub const FRAME_BYTES: usize = 12;
/// The FIFO holds 1024 bytes: 85 frames, 0.68 s at 125 Hz.
pub const FIFO_FRAMES: usize = 1024 / FRAME_BYTES;

/// Accelerometer ±16 g: 2048 counts per g.
pub const ACC_COUNTS_PER_G: i32 = 2048;
/// Gyroscope ±2000 °/s: 16.384 counts per °/s.
pub const GYRO_COUNTS_PER_DPS_X1000: i32 = 16_384;

pub struct Sh5001 {
    spi: Spi,
}

/// One reading: accelerometer then gyroscope, x, y, z, raw counts.
#[derive(Clone, Copy, Default)]
pub struct Sample {
    pub acc: [i16; 3],
    pub gyro: [i16; 3],
}

impl Sh5001 {
    pub fn new() -> Self {
        Sh5001 { spi: Spi::new(1, spi::Mode::Three, 32) }
    }

    pub fn read(&mut self, reg: u8, out: &mut [u8]) -> Result<(), spi::Error> {
        let mut buf = [0u8; spi::FIFO_BYTES];
        let n = out.len() + 1;
        buf[0] = 0x80 | reg;
        self.spi.transfer(&mut buf[..n])?;
        out.copy_from_slice(&buf[1..n]);
        Ok(())
    }

    pub fn write(&mut self, reg: u8, value: u8) -> Result<(), spi::Error> {
        let mut buf = [reg & 0x7f, value];
        self.spi.transfer(&mut buf)
    }

    fn modify(&mut self, reg: u8, keep: u8, set: u8) -> Result<(), spi::Error> {
        let mut v = [0u8];
        self.read(reg, &mut v)?;
        self.write(reg, (v[0] & keep) | set)
    }

    /// Raise INT0 (the SCP's EINT 2) when the accelerometer sees activity:
    /// any axis changing by more than `threshold` counts (1.95 mg each at
    /// ±16 g) for two samples. Latched until `motion_seen` reads the status.
    /// Registers from Senodia's reference driver (`SH5001_Init_Activity_Int`).
    pub fn watch_motion(&mut self, threshold: u16) -> Result<(), spi::Error> {
        const INT0_OUTPUT: u8 = 0x01;
        const INT1_OUTPUT: u8 = 0x04;
        const ACT_XYZ: u8 = 0x70;
        const INT_ACT: u8 = 0x10; // in INT_ENABLE0 and INT_PIN_MAP0
        // Level high, latched, cleared by reading the status; both pins driven.
        self.write(reg::INT_CONF, INT0_OUTPUT | INT1_OUTPUT)?;
        self.write(reg::ACT_INACT_CONF, ACT_XYZ)?;
        self.write(reg::ACT_THRESHOLD_L, threshold as u8)?;
        self.write(reg::ACT_THRESHOLD_H, (threshold >> 8) as u8)?;
        self.write(reg::ACT_TIME, 2)?;
        self.modify(reg::INT_PIN_MAP0, !INT_ACT, 0)?;
        self.write(reg::INT_ENABLE1, 0)?;
        self.write(reg::INT_ENABLE0, INT_ACT)?;
        // As the reference driver does for activity: bit 7 of ACC_CONF2 and of
        // an undocumented register cleared.
        self.modify(reg::ACC_CONF2, 0x7f, 0)?;
        self.modify(0xbd, 0x7f, 0)?;
        self.motion_seen().map(|_| ())
    }

    /// Stop watching for activity.
    pub fn unwatch_motion(&mut self) -> Result<(), spi::Error> {
        self.write(reg::INT_ENABLE0, 0)?;
        self.write(reg::INT_ENABLE1, 0)?;
        self.motion_seen().map(|_| ())
    }

    /// Whether activity was seen since the last call (and clear the latch).
    pub fn motion_seen(&mut self) -> Result<bool, spi::Error> {
        let mut status = [0u8; 3];
        self.read(reg::INT_STA0, &mut status)?;
        // Activity is bit 12 of (status1 << 8 | status0).
        Ok(status[1] & 0x10 != 0)
    }

    pub fn id(&mut self) -> Result<u8, spi::Error> {
        let mut v = [0u8];
        self.read(reg::CHIP_ID, &mut v)?;
        Ok(v[0])
    }

    /// 125 Hz (or the 110 Hz of chips on the slower oscillator), ±16 g,
    /// ±2000 °/s, filters on: the reference driver's settings.
    pub fn configure(&mut self) -> Result<(), spi::Error> {
        const ODR_125HZ: u8 = 0x03;
        const ACC_RANGE_16G: u8 = 0x30;
        const GYRO_RANGE_2000: u8 = 0x60;
        const CUTOFF_ODR_X040: u8 = 0x00;
        const FILTER_EN: u8 = 0x01;
        self.modify(reg::ACC_CONF0, 0xfc, FILTER_EN)?;
        self.modify(reg::ACC_CONF1, 0x80, ODR_125HZ | ACC_RANGE_16G)?;
        self.modify(reg::ACC_CONF2, 0xf0, CUTOFF_ODR_X040)?;
        self.modify(reg::GYRO_CONF0, 0x7c, FILTER_EN)?;
        self.modify(reg::GYRO_CONF1, 0x80, ODR_125HZ | GYRO_RANGE_2000)?;
        self.modify(reg::GYRO_CONF2, 0xf0, CUTOFF_ODR_X040)
    }

    pub fn sample(&mut self) -> Result<Sample, spi::Error> {
        let mut raw = [0u8; 12];
        self.read(reg::ACC_X_L, &mut raw)?;
        let w = |i: usize| i16::from_le_bytes([raw[2 * i], raw[2 * i + 1]]);
        Ok(Sample { acc: [w(0), w(1), w(2)], gyro: [w(3), w(4), w(5)] })
    }

    /// Record every sample in the FIFO, overwriting the oldest when full
    /// (stream mode): accelerometer and gyroscope, at the output rate. From
    /// Senodia's reference driver (`SH5001_InitFIFO`), with stream mode.
    pub fn fifo_start(&mut self) -> Result<(), spi::Error> {
        const RESET: u8 = 0x80;
        const MODE_STREAM: u8 = 0x02;
        /// Accelerometer and gyroscope x, y, z.
        const CHANNELS: u8 = 0x3f;
        /// Watermark (unused: no interrupt line), the reference's 120 bytes.
        const WATERMARK: u16 = 120;
        self.modify(reg::FIFO_CONF0, 0xff, RESET)?;
        // No down-sampling: every output sample.
        self.write(reg::FIFO_CONF4, 0)?;
        self.modify(reg::FIFO_CONF2, 0x88, ((WATERMARK >> 8) as u8) & 0x07)?;
        self.write(reg::FIFO_CONF3, CHANNELS)?;
        self.write(reg::FIFO_CONF1, WATERMARK as u8)?;
        self.modify(reg::FIFO_CONF0, 0x7f, 0)?;
        self.write(reg::FIFO_CONF0, MODE_STREAM)
    }

    pub fn fifo_stop(&mut self) -> Result<(), spi::Error> {
        self.write(reg::FIFO_CONF0, 0)
    }

    /// Bytes waiting in the FIFO, and its status bits.
    pub fn fifo_status(&mut self) -> Result<(usize, u8), spi::Error> {
        let mut v = [0u8; 2];
        self.read(reg::FIFO_STA0, &mut v)?;
        Ok(((usize::from(v[1] & 0x0f) << 8) | usize::from(v[0]), v[1] & 0x70))
    }

    /// Read whole frames from the FIFO, oldest first, into `out`; returns how
    /// many. Two frames per SPI transfer (the controller moves 32 bytes).
    pub fn fifo_read(&mut self, out: &mut [Sample]) -> Result<usize, spi::Error> {
        let (bytes, _) = self.fifo_status()?;
        let frames = (bytes / FRAME_BYTES).min(out.len());
        let mut done = 0;
        while done < frames {
            let n = (frames - done).min(2);
            let mut raw = [0u8; 2 * FRAME_BYTES];
            self.read(reg::FIFO_DATA, &mut raw[..n * FRAME_BYTES])?;
            for k in 0..n {
                let f = &raw[k * FRAME_BYTES..(k + 1) * FRAME_BYTES];
                let w = |i: usize| i16::from_le_bytes([f[2 * i], f[2 * i + 1]]);
                out[done + k] = Sample { acc: [w(0), w(1), w(2)], gyro: [w(3), w(4), w(5)] };
            }
            done += n;
        }
        Ok(frames)
    }

    /// The configuration registers, for the log.
    pub fn config(&mut self) -> Result<[u8; 6], spi::Error> {
        let mut v = [0u8; 6];
        self.read(reg::ACC_CONF0, &mut v)?;
        Ok(v)
    }
}

/// Accelerometer counts to m/s² × 1000.
pub fn acc_milli_si(counts: i16) -> i32 {
    (i64::from(counts) * 9_806_650 / (i64::from(ACC_COUNTS_PER_G) * 1000)) as i32
}

/// Gyroscope counts to rad/s × 1000.
pub fn gyro_milli_si(counts: i16) -> i32 {
    // counts / 16.384 °/s × π/180 × 1000
    (i64::from(counts) * 1_065_264 / 1_000_000) as i32
}
