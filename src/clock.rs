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
    VREQ_CTRL.write((1 << 0) | (1 << 16));
    GENERAL_CTRL.modify(|v| v & !0x3);
    SEC_CTRL.modify(|v| v & !(1 << 4));
    SYS_VAL.modify(|v| (v & !0x3ff) | 1);
    HIGH_VAL.modify(|v| (v & !0x1f) | 1);
    SLEEP_CTRL.modify(|v| (v & !(0x7f << 1)) | (1 << 1));
}

/// Run the core at `mhz`; true if that is one of the operating points.
pub fn set(mhz: u32) -> bool {
    let Some(point) = POINTS.iter().find(|p| p.mhz == mhz) else {
        log!(6, mhz, "no clock point {}", mhz);
        return false;
    };
    let trim = critical_section::with(|cs| {
        system::CALIBRATION.borrow_ref(cs).iter().find(|c| u32::from(c.mhz) == mhz).map(|c| u32::from(c.trim))
    });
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
                // Until sleep is ours: keep the oscillator running through `wfi`.
                ON_CTRL.modify(|v| v | HIGH_AO | HIGH_CORE_AO);
                SW_SEL.write(SEL_ULPOSC2);
            }
        }
        core0::gpr(3).write(mhz);
        core0::gpr(4).write(mhz);
    });
    log!(
        6,
        mhz,
        "clock {} MHz sel {:x} on {:x}",
        mhz,
        SW_SEL.read(),
        ON_CTRL.read()
    );
    true
}

/// The clock registers, for the log.
pub fn describe() -> [u32; 4] {
    [SW_SEL.read(), ENABLE.read(), SAFE_ACK.read(), Reg(clk::BASE + 0xc).read()]
}
