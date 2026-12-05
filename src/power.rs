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

