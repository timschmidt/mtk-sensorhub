//! The SCP's I2C controllers: MediaTek's I2C IP (Linux's `i2c-mt65xx`), I2C0
//! at `0x70028000`. Polled FIFO transfers of up to 8 bytes; a register read is
//! a write of the register number, then a separate read.

use crate::regs::Reg;
use crate::time;

const BASES: [usize; 3] = [0x7002_8000, 0x7002_9000, 0x7002_e000];

const DATA_PORT: usize = 0x00;
const SLAVE_ADDR: usize = 0x04;
/// Where newer versions of the IP take the address (`slave_addr_ver = 1` in
/// MediaTek's driver, as for this phone's own I2C controllers).
const SLAVE_ADDR1: usize = 0x94;
const INTR_MASK: usize = 0x08;
const INTR_STAT: usize = 0x0c;
const CONTROL: usize = 0x10;
const TRANSFER_LEN: usize = 0x14;
const TRANSAC_LEN: usize = 0x18;
pub const TIMING: usize = 0x20;
const START: usize = 0x24;
const FIFO_ADDR_CLR: usize = 0x38;
const SOFTRESET: usize = 0x50;
/// Clear the FIFO: bit 0 the FIFO, bit 1 the high-speed FIFO, bit 2 the
/// multi-channel one (MediaTek's `I2C_FIFO_ADDR_CLR_MCH`). Bit 0 alone
/// leaves the first byte ever written to be sent again and again.
const FIFO_CLEAR: u32 = 0x7;
// Version 2 of the register map (MT8183 and later).
const LTIMING: usize = 0x2c;
const HS: usize = 0x30;
const IO_CONFIG: usize = 0x34;
const CLOCK_DIV: usize = 0x48;
const DCM_EN: usize = 0xf88;
const EXT_CONF: usize = 0x28;
/// Start-condition timing for standard mode, as Linux sets it.
const ST_START_CON: u32 = 0x8001;

/// Clock steps per bit phase (see `new`).
const STEP: u32 = 8;

const STAT_COMP: u32 = 1 << 0;
const STAT_ACKERR: u32 = 1 << 1;
const STAT_HS_NACKERR: u32 = 1 << 2;
const STAT_ARB_LOST: u32 = 1 << 3;
const STAT_ALL: u32 = 0x1f;
const CONTROL_RS: u32 = 1 << 1;
const CONTROL_CLK_EXT_EN: u32 = 1 << 3;
const CONTROL_DIR_CHANGE: u32 = 1 << 4;
const TRANSFER_LEN_AUX: usize = 0x44;
const CONTROL_ACKERR_DET_EN: u32 = 1 << 5;

pub const FIFO_BYTES: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    Nack,
    Lost,
    Timeout,
    TooLong,
}

pub struct I2c {
    base: usize,
}

impl I2c {
    pub fn new(n: usize) -> Self {
        let _gate = crate::clock::Gate::open(crate::clock::GATE_I2C);
        let i2c = I2c { base: BASES[n] };
        i2c.reg(SOFTRESET).write(1);
        // The source divided by 5, then by 2 × STEP × 8: with STEP 64 (the
        // first, safe setting) a magnetometer sample took 6.2 ms on the bus.
        i2c.reg(CLOCK_DIV).write(0x0404);
        i2c.reg(TIMING).write(7 << 8 | (STEP - 1));
        i2c.reg(LTIMING).write(7 << 6 | (STEP - 1));
        i2c.reg(HS).write(0);
        i2c.reg(IO_CONFIG).write(3);
        i2c.reg(DCM_EN).write(0);
        i2c.reg(EXT_CONF).write(ST_START_CON);
        i2c
    }

    /// Set the clock divider register directly (bring-up).
    pub fn set_clock_div(&mut self, value: u32) {
        self.reg(CLOCK_DIV).write(value);
    }

    pub fn reg(&self, offset: usize) -> Reg {
        Reg(self.base + offset)
    }

    /// One transaction, in the order MediaTek's driver programs it: control,
    /// address, status, FIFO cleared, lengths, then the bytes to send, then
    /// start. `tx` bytes are written; with `rx` > 0 after `tx`, a repeated
    /// start reads `rx` bytes (or only reads if `tx` is empty).
    fn transact(&mut self, addr: u8, tx: &[u8], rx: usize) -> Result<(), Error> {
        let _gate = crate::clock::Gate::open(crate::clock::GATE_I2C);
        let read_only = tx.is_empty();
        let mut control = CONTROL_CLK_EXT_EN | CONTROL_ACKERR_DET_EN;
        if !read_only && rx > 0 {
            control |= CONTROL_DIR_CHANGE | CONTROL_RS;
        }
        self.reg(CONTROL).write(control);
        let address = u32::from(addr) << 1 | u32::from(read_only);
        self.reg(SLAVE_ADDR).write(address);
        self.reg(SLAVE_ADDR1).write(address);
        self.reg(INTR_STAT).write(STAT_ALL);
        self.reg(FIFO_ADDR_CLR).write(FIFO_CLEAR);
        self.reg(INTR_MASK).write(0);
        if read_only {
            self.reg(TRANSFER_LEN).write(rx as u32);
            self.reg(TRANSAC_LEN).write(1);
        } else if rx > 0 {
            self.reg(TRANSFER_LEN).write(tx.len() as u32);
            self.reg(TRANSFER_LEN_AUX).write(rx as u32);
            self.reg(TRANSAC_LEN).write(2);
        } else {
            self.reg(TRANSFER_LEN).write(tx.len() as u32);
            self.reg(TRANSAC_LEN).write(1);
        }
        for &b in tx {
            self.reg(DATA_PORT).write(u32::from(b));
        }
        self.reg(START).write(1);
        for _ in 0..2000 {
            let stat = self.reg(INTR_STAT).read();
            if stat & (STAT_ACKERR | STAT_HS_NACKERR) != 0 {
                self.reg(INTR_STAT).write(STAT_ALL);
                self.reg(SOFTRESET).write(1);
                return Err(Error::Nack);
            }
            if stat & STAT_ARB_LOST != 0 {
                self.reg(INTR_STAT).write(STAT_ALL);
                self.reg(SOFTRESET).write(1);
                return Err(Error::Lost);
            }
            if stat & STAT_COMP != 0 {
                self.reg(INTR_STAT).write(STAT_ALL);
                return Ok(());
            }
            time::spin_micros(10);
        }
        self.reg(SOFTRESET).write(1);
        Err(Error::Timeout)
    }

    fn check(tx: &[u8], rx: usize) -> Result<(), Error> {
        if tx.len() > FIFO_BYTES || rx > FIFO_BYTES || (tx.is_empty() && rx == 0) {
            return Err(Error::TooLong);
        }
        Ok(())
    }

    fn drain(&self, out: &mut [u8]) {
        let _gate = crate::clock::Gate::open(crate::clock::GATE_I2C);
        for b in out.iter_mut() {
            *b = self.reg(DATA_PORT).read() as u8;
        }
    }

    pub fn write(&mut self, addr: u8, data: &[u8]) -> Result<(), Error> {
        Self::check(data, 0)?;
        self.transact(addr, data, 0)
    }

    pub fn read(&mut self, addr: u8, out: &mut [u8]) -> Result<(), Error> {
        Self::check(&[], out.len())?;
        self.transact(addr, &[], out.len())?;
        self.drain(out);
        Ok(())
    }

    /// Write `data`, then with a repeated start read `out.len()` bytes.
    pub fn write_read(&mut self, addr: u8, data: &[u8], out: &mut [u8]) -> Result<(), Error> {
        if data.is_empty() || out.is_empty() {
            return Err(Error::TooLong);
        }
        Self::check(data, out.len())?;
        self.transact(addr, data, out.len())?;
        self.drain(out);
        Ok(())
    }

    /// Read `out.len()` bytes from register `reg` of device `addr`.
    pub fn read_reg(&mut self, addr: u8, reg: u8, out: &mut [u8]) -> Result<(), Error> {
        self.write_read(addr, &[reg], out)
    }

    pub fn write_reg(&mut self, addr: u8, reg: u8, value: u8) -> Result<(), Error> {
        self.write(addr, &[reg, value])
    }
}
