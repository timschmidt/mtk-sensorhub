//! The application processor's "awake" requests.
//!
//! Before each message to the SCP the kernel raises a bit in the always-on
//! infrastructure block (lock), and after it another (unlock), and waits for the
//! SCP to clear it. While a lock is held the SCP must not sleep deeply.

use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use crate::irq;
use crate::regs::{infra, irq as irqn};

/// Locks the kernel holds.
pub static AWAKE: AtomicI32 = AtomicI32::new(0);
/// Requests answered.
pub static BY_IRQ: AtomicU32 = AtomicU32::new(0);
/// Interrupts taken, and the last request seen.
pub static ENTRIES: AtomicU32 = AtomicU32::new(0);
pub static LAST_REQUEST: AtomicU32 = AtomicU32::new(0);

/// Answer what the kernel asks; true if it asked anything.
fn answer() -> bool {
    let requests = infra::IRQ_SET.read();
    LAST_REQUEST.store(requests, Ordering::Relaxed);
    let bits = requests & 0x5f;
    if bits == 0 {
        return false;
    }
    infra::IRQ_CLEAR.write(bits);
    if bits & infra::AWAKE_LOCK != 0 {
        AWAKE.fetch_add(1, Ordering::Relaxed);
    }
    if bits & infra::AWAKE_UNLOCK != 0 {
        AWAKE.fetch_sub(1, Ordering::Relaxed);
    }
    true
}

fn on_infra() {
    ENTRIES.fetch_add(1, Ordering::Relaxed);
    if answer() {
        BY_IRQ.fetch_add(1, Ordering::Relaxed);
    }
}

pub fn init() {
    irq::enable(irqn::INFRA, on_infra);
}

/// MediaTek's sleep handshake (its code at `0x95ae` and `0x967c`): before
/// `wfi`, request sleep with clock control `+0x34` bit 0 and wait for bit 30 of
/// `+0x9c`; after waking, withdraw the request.
const SLEEP_REQUEST: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0x34);
const SLEEP_STATUS: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0x9c);
pub static SLEEP_ACKS: AtomicU32 = AtomicU32::new(0);
pub static SLEEP_TIMEOUTS: AtomicU32 = AtomicU32::new(0);

pub fn before_sleep() {
    if !crate::clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        return;
    }
    SLEEP_REQUEST.modify(|v| v | 1);
    for _ in 0..50_000 {
        if SLEEP_STATUS.read() & (1 << 30) != 0 {
            SLEEP_ACKS.fetch_add(1, Ordering::Relaxed);
            return;
        }
    }
    SLEEP_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
}

pub fn after_sleep() {
    if crate::clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        SLEEP_REQUEST.modify(|v| v & !1);
    }
}
