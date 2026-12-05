//! Sensortek STK3A light and proximity sensor (product ID 0x52), on I2C0 at
//! 0x48. Registers mostly as in Sensortek's STK3x drivers (state 0x00, light
//! control 0x02, flags 0x10, proximity 0x11-0x12), but the light data is at
//! 0x15-0x16, big-endian, not 0x13: found by trying.

use crate::i2c::{Error, I2c};

pub const ADDRESS: u8 = 0x48;
pub const PRODUCT_ID: u8 = 0x52;

mod reg {
    pub const STATE: u8 = 0x00;
    pub const ALS_CTRL: u8 = 0x02;
    pub const FLAG: u8 = 0x10;
    pub const PRODUCT_ID: u8 = 0x3e;
}

const EN_PS: u8 = 1 << 0;
const EN_ALS: u8 = 1 << 1;

pub fn id(bus: &mut I2c) -> Result<u8, Error> {
    let mut v = [0u8];
    bus.read_reg(ADDRESS, reg::PRODUCT_ID, &mut v)?;
    Ok(v[0])
}

/// Light control: gain 3, integration about 100 ms (the STK3x drivers' 0x39).
/// The chip comes up with 0x05, whose integration outlasts a reading.
const ALS_CTRL: u8 = 0x39;
/// Lux per count at that setting, times 1000: against MediaTek's firmware in
/// the same light (359 lux, 313 counts). Approximate.
pub const LUX_PER_COUNT_X1000: i32 = 1147;

pub fn init(bus: &mut I2c) -> Result<(), Error> {
    bus.write_reg(ADDRESS, reg::ALS_CTRL, ALS_CTRL)
}

/// Switch light and proximity measurement on or off.
pub fn enable(bus: &mut I2c, light: bool, proximity: bool) -> Result<(), Error> {
    let state = if light { EN_ALS } else { 0 } | if proximity { EN_PS } else { 0 };
    bus.write_reg(ADDRESS, reg::STATE, state)
}

/// Flag bits: a new light, or proximity, result.
pub const FLAG_ALS_READY: u8 = 1 << 7;
pub const FLAG_PS_READY: u8 = 1 << 6;

pub struct Reading {
    pub flags: u8,
    pub proximity: u16,
    pub light: u16,
}

pub fn read(bus: &mut I2c) -> Result<Reading, Error> {
    let mut d = [0u8; 7];
    bus.read_reg(ADDRESS, reg::FLAG, &mut d)?;
    Ok(Reading {
        flags: d[0],
        proximity: u16::from_be_bytes([d[1], d[2]]),
        light: u16::from_be_bytes([d[5], d[6]]),
    })
}
