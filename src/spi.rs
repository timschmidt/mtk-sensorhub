//! The SCP's SPI controllers: MediaTek's SPI IP (Linux's `spi-mt65xx`), at
//! `0x7002a000` (SPI0) and `0x7002b000` (SPI1), driven here from the FIFO
//! without DMA. One transfer is up to 32 bytes, full duplex, chip select held
//! for its length.

use crate::regs::Reg;
use crate::time;

const BASES: [usize; 2] = [0x7002_a000, 0x7002_b000];
/// Clock gates of SPI0 and SPI1 in the SCP's clock control.
const CG_BITS: [u32; 2] = [1 << 13, 1 << 14];

const CFG0: usize = 0x00;
const CFG1: usize = 0x04;
const TX_DATA: usize = 0x10;
const RX_DATA: usize = 0x14;
const CMD: usize = 0x18;
const STATUS0: usize = 0x1c;
const PAD_SEL: usize = 0x24;
const CFG2: usize = 0x28;

const CMD_ACT: u32 = 1 << 0;
const CMD_RST: u32 = 1 << 2;
const CMD_CPHA: u32 = 1 << 8;
const CMD_CPOL: u32 = 1 << 9;
const CMD_TXMSBF: u32 = 1 << 12;
const CMD_RXMSBF: u32 = 1 << 13;

pub const FIFO_BYTES: usize = 32;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    /// Clock idles low, data sampled on the rising edge.
    Zero,
    /// Clock idles high, data sampled on the rising edge.
    Three,
}

#[derive(Debug)]
pub enum Error {
    TooLong,
    Timeout,
}

/// For the status log: the most polls a completed transfer needed, and
/// transfers that never completed.
pub static MOST_POLLS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static TIMEOUTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

pub struct Spi {
    base: usize,
    n: usize,
}

impl Spi {
    /// Bus `n` (0 or 1), with the clock divided by `2 * half_period`.
    pub fn new(n: usize, mode: Mode, half_period: u32) -> Self {
        let _gate = crate::clock::Gate::open(CG_BITS[n]);
        let spi = Spi { base: BASES[n], n };
        spi.reg(CMD).modify(|v| v | CMD_RST);
        spi.reg(CMD).modify(|v| v & !CMD_RST);
        let polarity = match mode {
            Mode::Zero => 0,
            Mode::Three => CMD_CPOL | CMD_CPHA,
        };
        spi.reg(CMD).write(CMD_TXMSBF | CMD_RXMSBF | polarity);
        spi.reg(PAD_SEL).write(0);
        let h = half_period.clamp(1, 0xffff) - 1;
        spi.reg(CFG2).write(h | h << 16);
        // Chip select: set-up and hold of a few clocks.
        spi.reg(CFG0).write(h | h << 16);
        spi
    }

    fn reg(&self, offset: usize) -> Reg {
        Reg(self.base + offset)
    }

    /// Send `buf` and replace it with what came back.
    pub fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() || buf.len() > FIFO_BYTES {
            return Err(Error::TooLong);
        }
        let _gate = crate::clock::Gate::open(CG_BITS[self.n]);
        let len = buf.len();
        // Chip select idle 4 clocks, one packet of `len` bytes.
        self.reg(CFG1).write(3 | ((len as u32 - 1) << 16));
        for chunk in buf.chunks(4) {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            self.reg(TX_DATA).write(u32::from_le_bytes(word));
        }
        let _ = self.reg(STATUS0).read();
        self.reg(CMD).modify(|v| v | CMD_ACT);
        let mut done = false;
        let mut polls = 0u32;
        for _ in 0..1000 {
            if self.reg(STATUS0).read() & 0x3 != 0 {
                done = true;
                break;
            }
            polls += 1;
            time::spin_micros(10);
        }
        if done {
            MOST_POLLS.fetch_max(polls, core::sync::atomic::Ordering::Relaxed);
        } else {
            TIMEOUTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }
        for chunk in buf.chunks_mut(4) {
            let word = self.reg(RX_DATA).read().to_le_bytes();
            let n = chunk.len();
            chunk.copy_from_slice(&word[..n]);
        }
        self.reg(CMD).modify(|v| v & !CMD_ACT);
        if done { Ok(()) } else { Err(Error::Timeout) }
    }
}
