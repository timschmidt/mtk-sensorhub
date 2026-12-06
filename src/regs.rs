//! The SCP's registers, at the addresses the SCP itself uses.
//!
//! The SCP sees its own register space (`0x107xxxxx` to the application
//! processor) at `0x700xxxxx`, and the application processor's peripherals
//! (`0x1xxxxxxx`) at `0x6xxxxxxx`.

/// A 32-bit memory-mapped register.
#[derive(Clone, Copy)]
pub struct Reg(pub usize);

impl Reg {
    #[inline(always)]
    pub fn read(self) -> u32 {
        // SAFETY: every `Reg` names a register of this chip.
        unsafe { core::ptr::read_volatile(self.0 as *const u32) }
    }

    #[inline(always)]
    pub fn write(self, value: u32) {
        // SAFETY: as above.
        unsafe { core::ptr::write_volatile(self.0 as *mut u32, value) }
    }

    #[inline(always)]
    pub fn modify(self, f: impl FnOnce(u32) -> u32) {
        self.write(f(self.read()));
    }

    pub const fn offset(self, bytes: usize) -> Reg {
        Reg(self.0 + bytes)
    }
}

/// Clock control.
pub mod clk {
    use super::Reg;
    pub const BASE: usize = 0x7002_1000;
    /// Clock gates: set bits enable the clock.
    /// Peripheral clock gates: reads the open ones; writing a 1 opens that
    /// gate (MediaTek's code writes single bits here).
    pub const CG: Reg = Reg(BASE + 0x30);
    /// Writing a 1 closes that gate (MediaTek's driver, e.g. `0xe2e0`).
    pub const CG_CLEAR: Reg = Reg(BASE + 0x58);
    pub const CG_TIMER_MCLK: u32 = 1 << 0;
    pub const CG_TIMER_BCLK: u32 = 1 << 1;
}

/// Core 0's configuration: reset, watchdog, general registers, monitors.
pub mod core0 {
    use super::Reg;
    pub const BASE: usize = 0x7003_0000;
    pub const WDT_CFG: Reg = Reg(BASE + 0x34);
    pub const WDT_KICK: Reg = Reg(BASE + 0x38);
    /// General register `n`. The kernel reads 1 and 2 (shared DRAM), writes 3
    /// (requested clock), reads 4 (current clock) and 5 (reboot state); 6 and 7
    /// are free, and Linux can read them, so they report our state.
    pub const fn gpr(n: usize) -> Reg {
        Reg(BASE + 0x40 + 4 * n)
    }
}

/// The interrupt controller of core 0.
pub mod intc {
    use super::Reg;
    pub const BASE: usize = 0x7003_2000;
    /// Words of 32 interrupts each.
    pub const WORDS: usize = 3;
    pub const GROUPS: usize = 15;
    pub const fn status(word: usize) -> Reg {
        Reg(BASE + 0x10 + 4 * word)
    }
    pub const fn enable(word: usize) -> Reg {
        Reg(BASE + 0x20 + 4 * word)
    }
    pub const fn group(group: usize, word: usize) -> Reg {
        Reg(BASE + 0x50 + 0x10 * group + 4 * word)
    }
    pub const fn group_status(group: usize, word: usize) -> Reg {
        Reg(BASE + 0x150 + 0x10 * group + 4 * word)
    }
    pub const fn wake_enable(word: usize) -> Reg {
        Reg(BASE + 0x240 + 4 * word)
    }
}

/// The general-purpose timers of core 0 (six, counting down).
pub mod timer {
    use super::Reg;
    pub const BASE: usize = 0x7003_3000;
    pub const fn enable(n: usize) -> Reg {
        Reg(BASE + 0x10 * n)
    }
    pub const fn reset_value(n: usize) -> Reg {
        Reg(BASE + 0x10 * n + 0x4)
    }
    pub const fn current(n: usize) -> Reg {
        Reg(BASE + 0x10 * n + 0x8)
    }
    pub const fn irq_ctrl(n: usize) -> Reg {
        Reg(BASE + 0x10 * n + 0xc)
    }
    pub const EN: u32 = 1 << 0;
    pub const CLK_32K: u32 = 0 << 4;
    pub const CLK_MASK: u32 = 3 << 4;
    pub const IRQ_EN: u32 = 1 << 0;
    pub const IRQ_STATUS: u32 = 1 << 4;
    pub const IRQ_CLR: u32 = 1 << 5;
}

/// Mailboxes to and from the application processor.
///
/// A mailbox's 256 bytes of shared memory are SCP SRAM, wherever the firmware
/// says in its init register; the application processor sees them at
/// `0x107fb000 + 0x1000 * n`. Its pins: the application processor raises
/// incoming ones (+0x100 on its side), we read and clear them at +0x108; we raise
/// outgoing ones at +0x104, which also reads back those not yet taken.
pub mod mbox {
    use super::Reg;
    pub const COUNT: usize = 4;
    pub const BYTES: usize = 0x100;
    const fn base(n: usize) -> usize {
        0x700f_b000 + 0x1000 * n
    }
    /// Where mailbox `n`'s memory is in SRAM.
    pub const fn init(n: usize) -> Reg {
        Reg(0x700a_5020 + 4 * n)
    }
    /// Incoming pins raised; write to clear.
    pub const fn incoming(n: usize) -> Reg {
        Reg(base(n) + 0x108)
    }
    /// Raise outgoing pins; reads back those not yet taken.
    pub const fn outgoing(n: usize) -> Reg {
        Reg(base(n) + 0x104)
    }
}

/// Access control of SRAM: three boundaries make four regions, each with a
/// permission word per bus master domain. MediaTek's firmware opens 0xb2000 to
/// 0xb4000, where the mailboxes are, to the application processor.
pub mod l2tcm {
    use super::Reg;
    pub const fn permission(n: usize) -> Reg {
        Reg(0x700a_5090 + 4 * n)
    }
    pub const fn boundary(n: usize) -> Reg {
        Reg(0x700a_50a0 + 4 * n)
    }
    pub const ENABLE: Reg = Reg(0x700a_50ac);
}

/// The application processor's always-on infrastructure block: its "awake"
/// requests to the SCP.
pub mod infra {
    use super::Reg;
    pub const IRQ_SET: Reg = Reg(0x6000_1b14);
    pub const IRQ_CLEAR: Reg = Reg(0x6000_1b18);
    pub const AWAKE_LOCK: u32 = 1 << 0;
    pub const AWAKE_UNLOCK: u32 = 1 << 1;
}

/// The kernel's general interrupts to the SCP (GIPC): it raises GIPC 4 to make
/// the SCP halt before resetting it.
pub mod gipc {
    use super::Reg;
    pub const SET: Reg = Reg(0x7002_4098);
    pub const CLEAR: Reg = Reg(0x7002_409c);
    pub const HALT: u32 = 1 << 16;
}

/// Interrupt numbers of the SCP.
pub mod irq {
    /// The external interrupt controller (MediaTek's descriptor `0x721a3`).
    pub const EINT: usize = 6;
    pub const TIMER0: usize = 15;
    /// Core 0's watchdog, before it resets the SCP (MediaTek's `0x7219d`).
    pub const WATCHDOG: usize = 37;
    pub const INFRA: usize = 41;
    /// The clock controller: waking from deep sleep (MediaTek's `0x721d9`).
    pub const CLOCK: usize = 42;
    /// The kernel's halt request, GIPC 4 (MediaTek's `scp_halt_isr`, `0x721a0`).
    pub const HALT: usize = 45;
    pub const MBOX0: usize = 60;
}

/// MediaTek's own control and status registers.
pub mod csr {
    pub const VIC_MILMS_G: u16 = 0x5c4;
    pub const VIC_MICAUSE: u16 = 0x5c5;
    pub const VIC_MIPEND_G0: u16 = 0x5d0;
    pub const VIC_MIMASK_G0: u16 = 0x5d8;
    pub const VIC_MIWAKEUP_G0: u16 = 0x5e0;
    pub const VIC_MILSEL_G0: u16 = 0x5e8;
    pub const MCTREN: u16 = 0x7c0;
    pub const MCTREN_VIC: u32 = 1 << 6;
}

/// Read a CSR named by a constant.
#[macro_export]
macro_rules! csr_read {
    ($csr:expr) => {{
        let value: u32;
        unsafe { core::arch::asm!("csrr {0}, {csr}", out(reg) value, csr = const $csr) };
        value
    }};
}

/// Write a CSR named by a constant.
#[macro_export]
macro_rules! csr_write {
    ($csr:expr, $value:expr) => {{
        let value: u32 = $value;
        unsafe { core::arch::asm!("csrw {csr}, {0}", in(reg) value, csr = const $csr) };
    }};
}

/// Set bits of a CSR named by a constant.
#[macro_export]
macro_rules! csr_set {
    ($csr:expr, $value:expr) => {{
        let value: u32 = $value;
        unsafe { core::arch::asm!("csrs {csr}, {0}", in(reg) value, csr = const $csr) };
    }};
}
