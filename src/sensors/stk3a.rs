//! Sensortek STK3A light and proximity sensor (product ID 0x52), on I2C0 at
//! 0x48, set up and read as MediaTek's firmware does ("stk3abx", read from its
//! code; see docs/HARDWARE.md, "STK3A as MediaTek's firmware drives it").
//!
//! Light: the light channel at 0x13-0x14 and the clear channel at 0x15-0x16,
//! big-endian; lux is the light channel scaled to gain 256, where a count is
//! about a lux, and the clear channel only steers the gain. Proximity: 0x11-0x12.

use crate::i2c::{Error, I2c};

pub const ADDRESS: u8 = 0x48;
pub const PRODUCT_ID: u8 = 0x52;

mod reg {
    pub const STATE: u8 = 0x00;
    pub const PS_CTRL: u8 = 0x01;
    pub const ALS_CTRL: u8 = 0x02;
    pub const LED_CTRL: u8 = 0x03;
    pub const WAIT: u8 = 0x05;
    pub const PS_THD_H: u8 = 0x06;
    pub const WAIT_HIGH: u8 = 0x0f;
    pub const FLAG: u8 = 0x10;
    pub const PRODUCT_ID: u8 = 0x3e;
    pub const PS_SPEED: u8 = 0x46;
    pub const PS_SPEED2: u8 = 0x47;
    pub const ALS_GAIN2: u8 = 0x4e;
    pub const FSM_RESTART: u8 = 0x5f;
    pub const SW_RESET: u8 = 0x80;
    pub const PS_MISC: u8 = 0x81;
    pub const PS_BGIR: u8 = 0xa0;
    pub const ALS_GAIN_C: u8 = 0xdb;
    pub const ALS_MISC: u8 = 0xe1;
}

const EN_PS: u8 = 1 << 0;
const EN_ALS: u8 = 1 << 1;
const EN_WAIT: u8 = 1 << 2;

/// Flag bits: a new light, or proximity, result.
pub const FLAG_ALS_READY: u8 = 1 << 7;
pub const FLAG_PS_READY: u8 = 1 << 6;

fn gain_code(gain: u16) -> u8 {
    match gain {
        1 => 0x00,
        4 => 0x10,
        16 => 0x20,
        64 => 0x30,
        128 => 0x40,
        _ => 0x50,
    }
}

pub fn id(bus: &mut I2c) -> Result<u8, Error> {
    let mut v = [0u8];
    bus.read_reg(ADDRESS, reg::PRODUCT_ID, &mut v)?;
    Ok(v[0])
}

fn modify(bus: &mut I2c, reg: u8, value: u8, mask: u8) -> Result<(), Error> {
    let mut v = [0u8];
    bus.read_reg(ADDRESS, reg, &mut v)?;
    bus.write_reg(ADDRESS, reg, (v[0] & !mask) | (value & mask))
}

/// Software reset; the chip needs 30 ms after it.
pub fn reset(bus: &mut I2c) -> Result<(), Error> {
    bus.write_reg(ADDRESS, reg::SW_RESET, 0)
}

/// MediaTek's set-up after the reset: light at gain 256 with 100 ms
/// integration; proximity's gain, LED current and wait.
pub fn init(bus: &mut I2c) -> Result<(), Error> {
    modify(bus, reg::ALS_CTRL, 0x55, 0x7f)?;
    modify(bus, reg::ALS_GAIN2, 0x50, 0x70)?;
    modify(bus, reg::ALS_GAIN_C, 0x00, 0xcc)?;
    modify(bus, reg::ALS_MISC, 0x10, 0x10)?;
    bus.write_reg(ADDRESS, reg::PS_CTRL, 0x54)?;
    bus.write_reg(ADDRESS, reg::LED_CTRL, 0x30)?;
    bus.write_reg(ADDRESS, reg::WAIT, 0x40)?;
    modify(bus, reg::WAIT_HIGH, 0x00, 0x0f)?;
    modify(bus, reg::PS_BGIR, 0x10, 0x10)?;
    modify(bus, reg::PS_MISC, 0xa0, 0xf0)
}

/// Set the light gain, then restart the chip's state machine (the caller
/// waits 30 ms, as MediaTek's driver does).
pub fn set_gain(bus: &mut I2c, gain: u16) -> Result<(), Error> {
    let code = gain_code(gain);
    modify(bus, reg::ALS_CTRL, code, 0x70)?;
    modify(bus, reg::ALS_GAIN2, code, 0x70)?;
    bus.write_reg(ADDRESS, reg::FSM_RESTART, 1)
}

/// Switch light and proximity measurement on or off. Proximity starts in the
/// chip's fast mode for its first readings (`proximity_settled` ends it), and
/// waits between readings when it runs alone.
pub fn enable(bus: &mut I2c, light: bool, proximity: bool) -> Result<(), Error> {
    if proximity {
        modify(bus, reg::PS_SPEED2, 0x33, 0x77)?;
        modify(bus, reg::PS_SPEED, 0x01, 0x03)?;
    }
    let state = if light { EN_ALS } else { 0 } | if proximity { EN_PS | if light { 0 } else { EN_WAIT } } else { 0 };
    modify(bus, reg::STATE, state, EN_ALS | EN_PS | EN_WAIT)
}

/// End proximity's fast start (after its third reading, as MediaTek's does).
pub fn proximity_settled(bus: &mut I2c) -> Result<(), Error> {
    modify(bus, reg::PS_SPEED2, 0x00, 0x77)?;
    modify(bus, reg::PS_SPEED, 0x00, 0x03)?;
    bus.write_reg(ADDRESS, reg::FSM_RESTART, 1)
}

/// The chip's own proximity thresholds.
pub fn set_thresholds(bus: &mut I2c, high: u16, low: u16) -> Result<(), Error> {
    let [h1, h0] = high.to_be_bytes();
    let [l1, l0] = low.to_be_bytes();
    for (i, v) in [h1, h0, l1, l0].into_iter().enumerate() {
        bus.write_reg(ADDRESS, reg::PS_THD_H + i as u8, v)?;
    }
    Ok(())
}

pub struct Reading {
    pub flags: u8,
    pub proximity: u16,
    /// The light channel (0x13).
    pub light: u16,
    /// The clear channel (0x15): only for the gain.
    pub clear: u16,
}

pub fn read(bus: &mut I2c) -> Result<Reading, Error> {
    let mut d = [0u8; 7];
    bus.read_reg(ADDRESS, reg::FLAG, &mut d)?;
    Ok(Reading {
        flags: d[0],
        proximity: u16::from_be_bytes([d[1], d[2]]),
        light: u16::from_be_bytes([d[3], d[4]]),
        clear: u16::from_be_bytes([d[5], d[6]]),
    })
}

/// The next gain after a reading, as MediaTek's driver steps it: down when
/// either channel passes 30000, up when both are at most 499.
pub fn next_gain(gain: u16, reading: &Reading) -> u16 {
    if reading.light > 30000 || reading.clear > 30000 {
        match gain {
            256 => 64,
            64 => 16,
            16 => 4,
            g => g,
        }
    } else if reading.light <= 499 && reading.clear <= 499 {
        match gain {
            1 => 4,
            4 => 16,
            16 => 64,
            64 | 128 => 256,
            g => g,
        }
    } else {
        gain
    }
}
