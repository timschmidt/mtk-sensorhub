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
}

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
