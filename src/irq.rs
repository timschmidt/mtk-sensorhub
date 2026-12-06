//! Interrupts: MediaTek's interrupt controller (INTC) in front of the RV55's
//! vectored interrupt controller (VIC).
//!
//! Each of the SCP's interrupts belongs to one of fifteen groups; the VIC
//! raises the core's machine external interrupt for a group and names it in a
//! CSR. We put every interrupt we use in group 1, find which one fired from the
//! group's status words, call its handler, which must silence the source, and
//! then clear the group at the VIC.

use crate::regs::{csr, intc};
use crate::{csr_read, csr_set, csr_write};

/// The group of every interrupt but the clock controller's wake-up, as most of
/// MediaTek's are (its descriptor table, `0x721a3` on).
const GROUP: usize = 4;
/// The clock controller's wake-up alone is in group 1 (MediaTek's `0x721d9`):
/// its deep sleep lets only that group wake the core (VIC `0x5d8` = 2).
pub const WAKE_GROUP: usize = 1;
const IRQS: usize = intc::WORDS * 32;

static mut HANDLERS: [Option<fn()>; IRQS] = [None; IRQS];

/// Clear the controller's set-up and turn on the VIC.
pub fn init() {
    for word in 0..intc::WORDS {
        intc::enable(word).write(0);
        intc::wake_enable(word).write(0);
        for group in 0..intc::GROUPS {
            intc::group(group, word).write(0);
        }
    }
    csr_write!(csr::VIC_MIMASK_G0, 0xffff_ffff);
    csr_write!(csr::VIC_MILSEL_G0, 0xffff_ffff);
    // Interrupt delivery per group while running; cleared around `wfi` in
    // clock-gated sleep (power.rs).
    csr_write!(csr::VIC_MIWAKEUP_G0, 0xffff_ffff);
    csr_set!(csr::MCTREN, csr::MCTREN_VIC);
}

/// Route `irq` to `handler`, as a source that wakes the core.
pub fn enable(irq: usize, handler: fn()) {
    enable_in(irq, handler, GROUP);
}

/// The same, in interrupt group `group`.
pub fn enable_in(irq: usize, handler: fn(), group: usize) {
    critical_section::with(|_| {
        // SAFETY: only touched with interrupts off.
        unsafe { (*core::ptr::addr_of_mut!(HANDLERS))[irq] = Some(handler) };
        let (word, mask) = (irq / 32, 1u32 << (irq % 32));
        intc::enable(word).modify(|v| v & !mask);
        intc::group(group, word).modify(|v| v | mask);
        intc::wake_enable(word).modify(|v| v | mask);
        intc::enable(word).modify(|v| v | mask);
    });
}

/// Turn on machine external interrupts.
pub fn start() {
    // SAFETY: handlers are in place.
    unsafe {
        core::arch::asm!("csrs mie, {0}", in(reg) 1u32 << 11);
        core::arch::asm!("csrsi mstatus, 8");
    }
}

/// Raw interrupt status, for discovery and debugging.
pub fn pending(word: usize) -> u32 {
    intc::status(word).read()
}

/// Called from the trap handler for a machine external interrupt.
/// Interrupts taken, by number: where the hub's wake-ups come from.
pub static COUNTS: [core::sync::atomic::AtomicU32; 96] = [const { core::sync::atomic::AtomicU32::new(0) }; 96];

pub fn dispatch() {
    let group = csr_read!(csr::VIC_MICAUSE) as usize;
    if group < intc::GROUPS {
        for word in (0..intc::WORDS).rev() {
            let mut status = intc::group_status(group, word).read();
            while status != 0 {
                let bit = 31 - status.leading_zeros() as usize;
                status &= !(1 << bit);
                // SAFETY: written only with interrupts off; we are in the handler.
                COUNTS[(word * 32 + bit).min(COUNTS.len() - 1)].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                match unsafe { (*core::ptr::addr_of!(HANDLERS))[word * 32 + bit] } {
                    Some(handler) => handler(),
                    None => crate::debug::unexpected_irq(word * 32 + bit),
                }
            }
        }
    }
    csr_write!(csr::VIC_MILMS_G, group as u32);
}
