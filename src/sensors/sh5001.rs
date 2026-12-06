//! Senodia SH5001 accelerometer and gyroscope, on SPI1.
//!
//! Register map and settings from Senodia's reference driver
//! (github.com/yuk1kaza/SH5001_on_ESP32C3); no datasheet is public.

use crate::spi::{self, Spi};

pub const CHIP_ID: u8 = 0xa1;
/// The register page select (see `Sh5001::select_page`).
const PAGE: u8 = 0x7f;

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
    pub const INT_PIN_MAP1: u8 = 0x67;
    pub const ORIENT_CONF1: u8 = 0x45;
    pub const FLAT_CONF: u8 = 0x4c;
    pub const TAP_CONF: u8 = 0x4e;
    pub const TAP_THRESHOLD_L: u8 = 0x4f;
    pub const TAP_THRESHOLD_H: u8 = 0x50;
    pub const TAP_DURATION: u8 = 0x51;
    pub const TAP_LATENCY: u8 = 0x52;
    pub const DOUBLE_TAP_WINDOW: u8 = 0x53;
    pub const FREE_FALL_THRESHOLD: u8 = 0x64;
    pub const FREE_FALL_TIME: u8 = 0x65;
}

/// Bytes per FIFO frame: accelerometer then gyroscope, x, y, z, 16 bits each.
pub const FRAME_BYTES: usize = 12;
/// The FIFO holds 1024 bytes: 85 frames, 0.68 s at 125 Hz.
pub const FIFO_FRAMES: usize = 1024 / FRAME_BYTES;

/// Accelerometer ±16 g: 2048 counts per g.
pub const ACC_COUNTS_PER_G: i32 = 2048;
/// Gyroscope ±2000 °/s: 16.384 counts per °/s.
pub const GYRO_COUNTS_PER_DPS_X1000: i32 = 16_384;

/// The detectors' interrupts: bit n of (byte 1 << 8 | byte 0), the same in
/// the enable registers (0x40, 0x41) and the status registers (0x16, 0x17).
pub mod int {
    pub const ORIENTATION: u16 = 1 << 0;
    pub const FLAT: u16 = 1 << 1;
    pub const SINGLE_TAP: u16 = 1 << 2;
    pub const DOUBLE_TAP: u16 = 1 << 3;
    pub const ACTIVITY: u16 = 1 << 4;
    pub const FREE_FALL: u16 = 1 << 8;
    /// The tap engine itself: single and double taps need it too.
    pub const TAP: u16 = 1 << 13;
}

/// Activity: a change of 40 counts (1.95 mg each at ±16 g), about 80 mg.
const ACTIVITY_THRESHOLD: u16 = 40;
/// Taps: a spike over about 0.3 g lasting at most 100 ms, quiet for 20 ms after;
/// a second within 500 ms makes a double tap. Tried by hand: at 125 Hz finger
/// taps are hardly ever seen (one single tap in eight), so the hub does not
/// offer double tap.
const TAP_THRESHOLD: u16 = 100;
/// From a sweep by hand (2026-12-06): 50 ms paired three double taps in
/// about five; 100/80, 200/20 none.
const TAP_DURATION_MS: u8 = 50;
const TAP_QUIET_MS: u8 = 20;
const DOUBLE_TAP_WINDOW_MS: u16 = 500;
/// Free fall: under 0.3 g (4 mg units) for 50 ms.
const FREE_FALL_THRESHOLD: u8 = 75;
const FREE_FALL_MS: u8 = 50;

pub struct Sh5001 {
    spi: Spi,
    /// The accelerometer at 440 Hz for the tap detector, its FIFO samples
    /// downsampled to 110 Hz.
    fast: bool,
}

/// One reading: accelerometer then gyroscope, x, y, z, raw counts.
#[derive(Clone, Copy, Default)]
pub struct Sample {
    pub acc: [i16; 3],
    pub gyro: [i16; 3],
}

impl Sh5001 {
    pub fn new() -> Self {
        Sh5001 { spi: Spi::new(1, spi::Mode::Three, 32), fast: false }
    }

    /// SPI addresses are 7 bits: registers from `0x80` up are reached by
    /// writing 1 to the page register `0x7f` first (Senodia's reference
    /// driver, `SH5001_SPI_REG_ACCESS`). The page survives our resets and
    /// reboots, since the chip stays powered: MediaTek's firmware can leave
    /// it on page 1, where every read of ours returned zeros.
    pub fn select_page(&mut self, upper: bool) -> Result<(), spi::Error> {
        let mut buf = [PAGE, u8::from(upper)];
        self.spi.transfer(&mut buf)
    }

    pub fn read(&mut self, reg: u8, out: &mut [u8]) -> Result<(), spi::Error> {
        if reg >= 0x80 {
            self.select_page(true)?;
        }
        let mut buf = [0u8; spi::FIFO_BYTES];
        let n = out.len() + 1;
        buf[0] = 0x80 | (reg & 0x7f);
        let result = self.spi.transfer(&mut buf[..n]);
        if reg >= 0x80 {
            self.select_page(false)?;
        }
        result?;
        out.copy_from_slice(&buf[1..n]);
        Ok(())
    }

    pub fn write(&mut self, reg: u8, value: u8) -> Result<(), spi::Error> {
        if reg >= 0x80 {
            self.select_page(true)?;
        }
        let mut buf = [reg & 0x7f, value];
        let result = self.spi.transfer(&mut buf);
        if reg >= 0x80 {
            self.select_page(false)?;
        }
        result
    }

    fn modify(&mut self, reg: u8, keep: u8, set: u8) -> Result<(), spi::Error> {
        let mut v = [0u8];
        self.read(reg, &mut v)?;
        self.write(reg, (v[0] & keep) | set)
    }

    /// The tap engine's timing: how long a tap may last and the quiet after
    /// it, in ms (Senodia's `tapTimeMs`, `tapWaitTimeMs`).
    pub fn set_tap_timing(&mut self, duration_ms: u8, quiet_ms: u8) -> Result<(), spi::Error> {
        self.write(reg::TAP_DURATION, duration_ms)?;
        self.write(reg::TAP_LATENCY, quiet_ms)
    }

    /// Set up the chip's motion detectors (Senodia's reference driver's
    /// registers), all reporting on INT0 (the SCP's EINT 2), latched until the
    /// status is read; none enabled yet (`set_interrupts`).
    pub fn detectors_init(&mut self) -> Result<(), spi::Error> {
        const INT0_OUTPUT: u8 = 0x01;
        const INT1_OUTPUT: u8 = 0x04;
        self.write(reg::INT_ENABLE0, 0)?;
        self.write(reg::INT_ENABLE1, 0)?;
        // Level high, latched, cleared by reading the status; both pins driven.
        self.write(reg::INT_CONF, INT0_OUTPUT | INT1_OUTPUT)?;
        self.write(reg::INT_PIN_MAP0, 0)?;
        self.write(reg::INT_PIN_MAP1, 0)?;
        // Activity: any axis, `ACTIVITY_THRESHOLD`, two samples.
        self.write(reg::ACT_INACT_CONF, 0x70)?;
        self.write(reg::ACT_THRESHOLD_L, ACTIVITY_THRESHOLD as u8)?;
        self.write(reg::ACT_THRESHOLD_H, (ACTIVITY_THRESHOLD >> 8) as u8)?;
        self.write(reg::ACT_TIME, 2)?;
        // Taps on any axis (bits 3-1 of 0x4e; bits 7 and 0 belong to activity).
        self.modify(reg::TAP_CONF, 0x81, 0x0e)?;
        self.write(reg::TAP_THRESHOLD_L, TAP_THRESHOLD as u8)?;
        self.modify(reg::TAP_THRESHOLD_H, 0xe0, ((TAP_THRESHOLD >> 8) as u8) & 0x1f)?;
        self.write(reg::TAP_DURATION, TAP_DURATION_MS)?;
        self.write(reg::TAP_LATENCY, TAP_QUIET_MS)?;
        self.write(reg::DOUBLE_TAP_WINDOW, (DOUBLE_TAP_WINDOW_MS / 2) as u8)?;
        // Free fall: |a| under the threshold (4 mg units at ±16 g) this long.
        self.write(reg::FREE_FALL_THRESHOLD, FREE_FALL_THRESHOLD)?;
        self.write(reg::FREE_FALL_TIME, FREE_FALL_MS)?;
        // Flat: held 400 ms, within the reference driver's angle setting 8.
        self.modify(reg::ORIENT_CONF1, 0xf3, 0x04)?;
        self.write(reg::FLAT_CONF, 0x40 | 8)?;
        // As the reference driver does for activity: bit 7 of ACC_CONF2 and of
        // an undocumented register cleared.
        self.modify(reg::ACC_CONF2, 0x7f, 0)?;
        self.modify(0xbd, 0x7f, 0)?;
        self.take_interrupts().map(|_| ())
    }

    /// Run the accelerometer at 440 Hz (the tap detector sees short taps at
    /// 110 Hz rarely) while keeping the FIFO's rate, or back at 110 Hz.
    pub fn set_fast(&mut self, fast: bool) -> Result<(), spi::Error> {
        const ODR_440HZ: u8 = 0x01;
        const ODR_110HZ: u8 = 0x03;
        self.fast = fast;
        self.modify(reg::ACC_CONF1, 0xf0, if fast { ODR_440HZ } else { ODR_110HZ })?;
        self.write(reg::FIFO_CONF4, if fast { 0x80 | 1 << 4 } else { 0 })
    }

    /// Enable exactly the detectors in `mask` (`int::*`).
    pub fn set_interrupts(&mut self, mask: u16) -> Result<(), spi::Error> {
        self.write(reg::INT_ENABLE0, mask as u8)?;
        self.write(reg::INT_ENABLE1, (mask >> 8) as u8)
    }

    /// The detectors that fired since the last call (`int::*`); reading
    /// releases the latch.
    pub fn take_interrupts(&mut self) -> Result<u16, spi::Error> {
        Ok(self.take_interrupts_detail()? as u16)
    }

    /// All four status bytes (`INT_STA0`-`INT_STA3`), the first in the low byte.
    pub fn take_interrupts_detail(&mut self) -> Result<u32, spi::Error> {
        let mut status = [0u8; 4];
        self.read(reg::INT_STA0, &mut status)?;
        Ok(u32::from_le_bytes(status))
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
        // The reference sets "bypass" with the filter, for both.
        const BYPASS_EN: u8 = 0x02;
        self.modify(reg::ACC_CONF0, 0xfc, FILTER_EN | BYPASS_EN)?;
        self.modify(reg::ACC_CONF1, 0x80, ODR_125HZ | ACC_RANGE_16G)?;
        self.modify(reg::ACC_CONF2, 0xf0, CUTOFF_ODR_X040)?;
        self.modify(reg::GYRO_CONF0, 0x7c, FILTER_EN | BYPASS_EN)?;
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
        // Every output sample; or, with the accelerometer at 440 Hz, every
        // fourth of its (bit 7 enables, bits 4-6 = 1 is a quarter).
        self.write(reg::FIFO_CONF4, if self.fast { 0x80 | 1 << 4 } else { 0 })?;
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
