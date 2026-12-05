//! Senodia ST480 magnetometer ("st480ms" in MediaTek's firmware), on I2C0 at
//! 0x0c. Protocol from MediaTek's driver: ID `98 ba` at 0x0a; writing 1 to 0x10
//! starts a single measurement, writing 0 to 0x31 stops; status at 0x00 (bit 0:
//! a result is ready; 0x08 while measuring), data from 0x01: X, Y, Z as signed
//! 16-bit little-endian, then a fourth word (temperature, unused).

use crate::i2c::{Error, I2c};

pub const ADDRESS: u8 = 0x0c;
pub const ID: [u8; 2] = [0x98, 0xba];

mod reg {
    pub const STATUS: u8 = 0x00;
    pub const DATA: u8 = 0x01;
    pub const ID: u8 = 0x0a;
    pub const MEASURE: u8 = 0x10;
    pub const STOP: u8 = 0x31;
}

pub const STATUS_READY: u8 = 1 << 0;

/// Microtesla per count times 1000. The ST480M datasheet gives 667 counts per
/// gauss on X and Y (0.15 uT) and 400 on Z; on this phone, turned through all
/// orientations, Z fits the same field as X and Y only at 0.15 uT too (all
/// three about 59 uT), so all three use it.
pub const NT_PER_COUNT: [i32; 3] = [150, 150, 150];

/// The chip's axes in Android's frame (x right, y up, z out of the screen):
/// Android = (chip y, -chip x, -chip z), found from the angle between field and
/// gravity staying constant while the phone turned (MediaTek's driver also
/// negates Z).
pub fn to_android(v: [i32; 3]) -> [i32; 3] {
    [v[1], -v[0], -v[2]]
}

pub fn id(bus: &mut I2c) -> Result<[u8; 2], Error> {
    let mut v = [0u8; 2];
    bus.read_reg(ADDRESS, reg::ID, &mut v)?;
    Ok(v)
}

pub fn start(bus: &mut I2c) -> Result<(), Error> {
    bus.write_reg(ADDRESS, reg::MEASURE, 1)
}

pub fn stop(bus: &mut I2c) -> Result<(), Error> {
    bus.write_reg(ADDRESS, reg::STOP, 0)
}

/// The status and, when it says ready, the counts.
pub fn read(bus: &mut I2c) -> Result<(u8, [i16; 3]), Error> {
    let mut s = [0u8];
    bus.read_reg(ADDRESS, reg::STATUS, &mut s)?;
    let mut d = [0u8; 6];
    if s[0] & STATUS_READY != 0 {
        bus.read_reg(ADDRESS, reg::DATA, &mut d)?;
    }
    let v = |i: usize| i16::from_le_bytes([d[i], d[i + 1]]);
    Ok((s[0], [v(0), v(2), v(4)]))
}
