//! The executor: Embassy's raw executor, with an idle step of our own, so that
//! what the SCP does while there is no work is ours to choose.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_executor::{Spawner, raw};

static WORK: AtomicBool = AtomicBool::new(false);

#[unsafe(export_name = "__pender")]
fn pender(_context: *mut ()) {
    WORK.store(true, Ordering::SeqCst);
}

/// What to do with nothing to do.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Idle {
    /// Keep running (debugging, and while the kernel needs SRAM writes).
    Spin = 0,
    /// Wait for an interrupt.
    Wait = 1,
}

static IDLE: AtomicU8 = AtomicU8::new(Idle::Wait as u8);

/// How many times the core has slept (each ends in a wake-up): a measure of
/// how often the hub has work, for the status log.
pub static SLEEPS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

pub fn set_idle(idle: Idle) {
    IDLE.store(idle as u8, Ordering::Relaxed);
}

/// Run tasks forever, starting with what `init` spawns.
pub fn run(init: impl FnOnce(Spawner)) -> ! {
    static mut EXECUTOR: Option<raw::Executor> = None;
    // SAFETY: run is called once and never returns.
    let executor: &'static raw::Executor =
        unsafe { (*core::ptr::addr_of_mut!(EXECUTOR)).insert(raw::Executor::new(core::ptr::null_mut())) };
    init(executor.spawner());
    loop {
        // SAFETY: one executor, polled from one place.
        unsafe { executor.poll() };
        critical_section::with(|_| {
            if !WORK.swap(false, Ordering::SeqCst) && IDLE.load(Ordering::Relaxed) == Idle::Wait as u8 {
                // An interrupt ends the wait even with interrupts masked; it is
                // taken when the critical section ends.
                // As MediaTek's idle path: a data-cache barrier before the
                // wait and an instruction-cache barrier after.
                crate::power::before_sleep();
                crate::cache::op(crate::cache::BARRIER_DCACHE);
                unsafe { core::arch::asm!("wfi") };
                SLEEPS.fetch_add(1, Ordering::Relaxed);
                crate::cache::op(crate::cache::BARRIER_ICACHE);
                crate::power::after_sleep();
            }
        });
    }
}
