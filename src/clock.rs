//! The SCP's core clock.
//!
//! The SCP runs either on the "system" clock, the application processor's
//! `scp_sel` mux (26 MHz or a PLL, the kernel's to choose), or on its own
//! ultra-low-power oscillator, ULPOSC2, which the kernel calibrates at boot and
//! whose trim values it sends us (`system::CALIBRATION`). After asking us for a
//! clock (message 4) the kernel waits for general register 4 to show it, then
//! switches its mux off unless the operating point needs a PLL: by then we must
//! run on ULPOSC2, or we stop.
//!
//! The operating points are the device tree's `dvfs-opp` of `scp_dvfs`: 250, 330
//! and 400 MHz on ULPOSC2, 624 MHz on the system clock (UNIVPLL_D4).

use crate::regs::{Reg, clk, core0};
use crate::{log, system, time};

/// Clock select: 0 system, 1 32 kHz, 2 ULPOSC2, 3 ULPOSC1.
const SW_SEL: Reg = Reg(clk::BASE);
const SEL_SYSTEM: u32 = 0;
const SEL_ULPOSC2: u32 = 2;
/// Bit 0: request the system clock; bit 1: enable the high (ULPOSC) clock.
const ENABLE: Reg = Reg(clk::BASE + 0x4);
/// Bit 0: system clock ready; bit 1: high clock ready.
const SAFE_ACK: Reg = Reg(clk::BASE + 0x8);
/// Bit 0: the system clock is running.
const SYS_STATUS: Reg = Reg(clk::BASE + 0xc);
const DIV_SEL: Reg = Reg(clk::BASE + 0x24);
/// Bit 1: ULPOSC2's clock to the core.
const HIGH_CORE_CG: Reg = Reg(clk::BASE + 0x5c);
/// Bit 0: keep the high clock on while the core waits for interrupts; bit 4:
/// the same for the core's branch of it; bit 5: ULPOSC2 off.
const ON_CTRL: Reg = Reg(clk::BASE + 0x6c);
const HIGH_AO: u32 = 1 << 0;
const HIGH_CORE_AO: u32 = 1 << 4;

/// ULPOSC2's configuration, in the application processor's APMIXEDSYS.
const ULPOSC2_CON0: Reg = Reg(0x6000_c2c0);
const ULPOSC2_CON1: Reg = Reg(0x6000_c2c4);
const ULPOSC2_CON2: Reg = Reg(0x6000_c2c8);
const CALI_MASK: u32 = 0x7f;

struct Point {
    mhz: u32,
    /// ULPOSC2's control register 0 (its trim replaced by the kernel's), or
    /// None for the system clock.
    con0: Option<u32>,
}

const POINTS: [Point; 4] = [
    Point { mhz: 250, con0: Some(0x38_a940) },
    Point { mhz: 330, con0: Some(0x52_a940) },
    Point { mhz: 400, con0: Some(0x5e_a940) },
    Point { mhz: 624, con0: None },
];
/// The clock the SCP runs at until the kernel asks for another.
pub const DEFAULT_MHZ: u32 = 250;
const CON1: u32 = 0x2900;
const CON2: u32 = 0x41;

fn ulposc2_off() {
    HIGH_CORE_CG.modify(|v| v & !(1 << 1));
    time::spin_micros(50);
    ON_CTRL.modify(|v| v | (1 << 5));
    time::spin_micros(50);
}

fn ulposc2_on() -> bool {
    ENABLE.modify(|v| v | (1 << 1));
    ON_CTRL.modify(|v| v & !(1 << 5));
    time::spin_micros(150);
    let mut ready = false;
    for _ in 0..100 {
        if SAFE_ACK.read() & (1 << 1) != 0 {
            ready = true;
            break;
        }
        time::spin_micros(10);
    }
    HIGH_CORE_CG.modify(|v| v | (1 << 1));
    time::spin_micros(50);
    ready
}

/// Experiment: the longest settle times for the clocks after sleep.
const SLOW_SETTLE: bool = false;
const SYS_VAL: Reg = Reg(clk::BASE + 0x14);
const HIGH_VAL: Reg = Reg(clk::BASE + 0x18);
/// Bits 1-7: how long the core idles before it drops its voltage request.
const SLEEP_CTRL: Reg = Reg(clk::BASE + 0x20);
/// Bit 0: voltage request in hardware mode; bit 16: the same for DVFS.
const VREQ_CTRL: Reg = Reg(clk::BASE + 0x54);
const GENERAL_CTRL: Reg = Reg(clk::BASE + 0x9c);
/// Secure control: bit 4 keeps the voltage request from the hardware.
const SEC_CTRL: Reg = Reg(0x700a_5000);

/// Settle times and the voltage request, as ChromiumOS EC sets them for the
/// RV55 and MediaTek's firmware sets the request count.
pub fn init() {
    // A sleep request left by an earlier run survives resets and reboots.
    Reg(clk::BASE + 0x34).modify(|v| v & !1);
    VREQ_CTRL.write((1 << 0) | (1 << 16));
    GENERAL_CTRL.modify(|v| v & !0x3);
    SEC_CTRL.modify(|v| v & !(1 << 4));
    let (sys, high) = if SLOW_SETTLE { (0x3ff, 0x1f) } else { (1, 1) };
    SYS_VAL.modify(|v| (v & !0x3ff) | sys);
    HIGH_VAL.modify(|v| (v & !0x1f) | high);
    SLEEP_CTRL.modify(|v| (v & !(0x7f << 1)) | (1 << 1));
}

/// Gate the core's clock in `wfi` (`MCTREN` bit 7), as MediaTek's firmware does.
const DEEP_SLEEP: bool = false;
/// Whether the core's clock is gated in `wfi` (set once the oscillator runs).
pub static CLOCK_GATED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The clock control as MediaTek's firmware leaves it while running on ULPOSC2,
/// read from the application processor: hardware sleep on `wfi` (+0x20 = 3),
/// no always-on bits, and registers whose meaning is not known yet.
fn sleep_like_mediatek() {
    ON_CTRL.modify(|v| v & !(HIGH_AO | HIGH_CORE_AO));
    // MediaTek's sleep set-up (its code at 0x9942): clock gating of the core
    // on `wfi`, then these bits, then sleep enabled.
    // MediaTek's firmware also sets MCTREN bit 7 here (clock gating of the
    // core in `wfi`, which lets the SCP into deep sleep). For us the first
    // instruction after waking then faults, even with the longest settle
    // times; see docs/HARDWARE.md, "Deep sleep".
    if DEEP_SLEEP {
        // SAFETY: MCTREN's clock gating of the core in `wfi`.
        unsafe { core::arch::asm!("csrs 0x7c0, {0}", in(reg) 1u32 << 7) };
        CLOCK_GATED.store(true, core::sync::atomic::Ordering::Relaxed);
    }
    Reg(clk::BASE + 0x34).modify(|v| v & !1);
    Reg(clk::BASE + 0x40).modify(|v| v & !3);
    SLEEP_CTRL.modify(|v| v & !0x101);
    SLEEP_CTRL.write(3);
    // As MediaTek's firmware has it: bit 30 of the general control.
    GENERAL_CTRL.modify(|v| v | (1 << 30));
    // Set in MediaTek's firmware while it runs, unnamed: core 0's +0x1c and
    // the system configuration's +0xf0.
    Reg(crate::regs::core0::BASE + 0x1c).write(1);
    Reg(0x7002_40f0).write(0x10);
    Reg(0x7002_40f4).write(0x8033);
    for (offset, value) in [(0xa0, 0x1), (0xf4, 0x2000_0001)] {
        Reg(clk::BASE + offset).write(value);
    }
    // MediaTek's sleep set-up (0x99e4-0x9a1c): `+0xf0` bit 0 is armed only
    // just before deep sleep (`power::before_sleep`) and disarmed by the clock
    // controller's interrupt on waking (42, `power::on_wake`), which `+0xf8`
    // bit 0 enables. Our first copy of these registers was read while
    // MediaTek's firmware slept, and left bit 0 armed for good.
    Reg(clk::BASE + 0xf0).write(0x2000_0000);
    Reg(clk::BASE + 0xf8).modify(|v| v | 1);
}

/// Run the core at `mhz`; true if that is one of the operating points.
pub fn set(mhz: u32) -> bool {
    let Some(point) = POINTS.iter().find(|p| p.mhz == mhz) else {
        log!(6, mhz, "no clock point {}", mhz);
        return false;
    };
    use core::sync::atomic::Ordering;
    // The kernel asks again every 2 ms until general register 4 shows the
    // clock, and switches the system clock off as soon as it does; a repeated
    // request handled after that must not park us on it.
    if CURRENT_MHZ.load(Ordering::Relaxed) == mhz {
        DUPLICATES.fetch_add(1, Ordering::Relaxed);
        core0::gpr(3).write(mhz);
        core0::gpr(4).write(mhz);
        return true;
    }
    let trim = critical_section::with(|cs| {
        system::CALIBRATION.borrow_ref(cs).iter().find(|c| u32::from(c.mhz) == mhz).map(|c| u32::from(c.trim))
    });
    // Our own request for the system clock, for as long as we run on it.
    let system = SystemClock::request();
    if SYS_STATUS.read() & 1 == 0 {
        log!(6, mhz, "no system clock for {} MHz", mhz);
        return false;
    }
    critical_section::with(|_| {
        // Park on the system clock: the kernel keeps it on while it asks.
        DIV_SEL.write(0);
        SW_SEL.write(SEL_SYSTEM);
        ulposc2_off();
        if let Some(con0) = point.con0 {
            let trim = trim.unwrap_or(con0 & CALI_MASK);
            ULPOSC2_CON0.write((con0 & !CALI_MASK) | (trim & CALI_MASK));
            ULPOSC2_CON1.write(CON1);
            ULPOSC2_CON2.write(CON2);
            time::spin_micros(50);
            if ulposc2_on() {
                SW_SEL.write(SEL_ULPOSC2);
                sleep_like_mediatek();
                // Move the peripherals too, now, while the system clock still
                // runs: a clock select switches only while both its clocks run,
                // and the kernel turns the system clock off after this.
                let spi = select(SPI_SEL, 2);
                // The UARTs too: on the system clock they would hold it.
                UART_SEL.write(2 | 2 << 16);
                clk::CG.modify(|v| v | (1 << 3) | (1 << 4));
                let i2c = select(I2C_SEL, 3);
                PERIPHERALS_ON_OSCILLATOR.store(spi && i2c, core::sync::atomic::Ordering::Relaxed);
            }
        }
        CURRENT_MHZ.store(mhz, Ordering::Relaxed);
        core0::gpr(3).write(mhz);
        core0::gpr(4).write(mhz);
    });
    drop(system);
    log!(6, mhz, "clock {} MHz sel {:x} on {:x}", mhz, SW_SEL.read(), ON_CTRL.read());
    true
}

/// The operating point we run at (0 until the first), and repeated requests
/// for it.
static CURRENT_MHZ: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static DUPLICATES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The clock registers, for the log.
pub fn describe() -> [u32; 4] {
    [SW_SEL.read(), ENABLE.read(), SAFE_ACK.read(), Reg(clk::BASE + 0xc).read()]
}

/// Whether the peripheral clocks moved to the oscillator.
pub static PERIPHERALS_ON_OSCILLATOR: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

static SYSTEM_USERS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The system clock (26 MHz), for as long as the guard lives. The SCP's
/// peripherals (SPI, I2C, …) run from it, and the kernel switches it off once
/// the core runs on its oscillator: an access to a peripheral without it stalls
/// the bus, and the core, until someone turns it back on. Like MediaTek's
/// firmware, we count users and ask for it while there are any.
pub struct SystemClock(());

impl SystemClock {
    pub fn request() -> Self {
        use core::sync::atomic::Ordering;
        let first = critical_section::with(|_| {
            let users = SYSTEM_USERS.load(Ordering::Relaxed);
            SYSTEM_USERS.store(users + 1, Ordering::Relaxed);
            if users == 0 {
                ENABLE.modify(|v| v | 1);
            }
            users == 0
        });
        if first {
            // MediaTek's firmware waits 700 us, then for both acknowledgements.
            time::spin_micros(700);
            for _ in 0..1000 {
                if SAFE_ACK.read() & 1 != 0 && SYS_STATUS.read() & 1 != 0 {
                    break;
                }
                time::spin_micros(10);
            }
        }
        SystemClock(())
    }
}

impl Drop for SystemClock {
    fn drop(&mut self) {
        use core::sync::atomic::Ordering;
        critical_section::with(|_| {
            let users = SYSTEM_USERS.load(Ordering::Relaxed) - 1;
            SYSTEM_USERS.store(users, Ordering::Relaxed);
            if users == 0 {
                ENABLE.modify(|v| v & !1);
            }
        });
    }
}

/// Clock source of the SPI controllers: 0 system, 2 ULPOSC; bits 8-11 read
/// back the source in use, one-hot.
const SPI_SEL: Reg = Reg(clk::BASE + 0x4c);
/// Clock sources of UART0 (bits 0-1) and UART1 (bits 16-17): 2 is ULPOSC.
const UART_SEL: Reg = Reg(clk::BASE + 0x44);
/// Clock source of the I2C controllers; MediaTek's firmware uses 3.
const I2C_SEL: Reg = Reg(clk::BASE + 0x50);

fn select(reg: Reg, value: u32) -> bool {
    reg.write(value);
    for _ in 0..1000 {
        if reg.read() & 0xf00 == 0x100 << value {
            return true;
        }
        time::spin_micros(1);
    }
    false
}

/// Clock the SPI controllers from the oscillator, as MediaTek's firmware does:
/// the system clock may be off.
pub fn spi_from_oscillator() -> bool {
    select(SPI_SEL, 2)
}

/// Clock the I2C controllers as MediaTek's firmware does, and ungate them.
pub fn i2c_clock() -> bool {
    clk::CG.modify(|v| v | (1 << 3) | (1 << 4));
    select(I2C_SEL, 3)
}

/// The I2C clock select, for the log.
pub fn i2c_select() -> u32 {
    I2C_SEL.read()
}

/// Clock gates a peripheral needs, set while the guard lives and cleared after:
/// a gate left open keeps the SCP out of deep sleep. Counted per bit.
pub struct Gate(u32);

static GATE_USERS: [core::sync::atomic::AtomicU8; 32] = [const { core::sync::atomic::AtomicU8::new(0) }; 32];

impl Gate {
    pub fn open(bits: u32) -> Self {
        critical_section::with(|_| {
            for bit in 0..32 {
                if bits & (1 << bit) != 0 && GATE_USERS[bit].fetch_add(1, core::sync::atomic::Ordering::Relaxed) == 0 {
                    clk::CG.write(1 << bit);
                }
            }
        });
        Gate(bits)
    }
}

impl Drop for Gate {
    fn drop(&mut self) {
        critical_section::with(|_| {
            for bit in 0..32 {
                if self.0 & (1 << bit) != 0 && GATE_USERS[bit].fetch_sub(1, core::sync::atomic::Ordering::Relaxed) == 1 {
                    // Writing 0 to the gate register closes nothing: it only
                    // sets. The clear register does.
                    clk::CG_CLEAR.write(1 << bit);
                }
            }
        });
    }
}

/// The gates of SPI1, and of the I2C/I3C controllers.
pub const GATE_SPI1: u32 = 1 << 14;
pub const GATE_I2C: u32 = (1 << 21) | (1 << 22);
