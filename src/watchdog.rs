//! Core 0's watchdog. Something before us (the secure firmware or the
//! kernel's start-up) leaves it running, and on expiry the kernel resets the
//! SCP (`RESET_TYPE_WDT`); so we set our own period and feed it.

use embassy_time::Timer;

use crate::regs::core0;

const ENABLE: u32 = 1 << 31;
/// Watchdog counts per second: 0xfffff is 31 s.
const HZ: u32 = 33_825;
const PERIOD_SECONDS: u32 = 8;
const FEED_SECONDS: u64 = 2;

/// The configuration found at start, for the log.
pub fn found() -> u32 {
    core0::WDT_CFG.read()
}

pub fn init() {
    core0::WDT_CFG.write(0);
    core0::WDT_CFG.write(ENABLE | (HZ * PERIOD_SECONDS));
    feed();
}

/// What general register 5 must read before the kernel resets the SCP
/// (`CORE_RDY_TO_REBOOT`).
const READY_TO_REBOOT: u32 = 0x34;

/// Halt requests from the kernel since start.
pub static HALTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Answer the kernel's halt request as MediaTek's firmware does (`scp_halt_isr`,
/// then its code at `0x221ea` and `0x221f8`): stop the watchdog, report "ready
/// to reboot" in general register 5, silence every interrupt and wait in `wfi`
/// until the kernel resets us. The kernel raises it when we leave an awake
/// request unanswered; without this answer it waits a second for the core to
/// stop, logs "reset timeout", and after 30 such resets may panic.
fn halt() {
    HALTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    core0::WDT_CFG.write(0);
    core0::gpr(5).write(READY_TO_REBOOT);
    // SAFETY: we never return; nothing runs after this but the kernel's reset.
    unsafe {
        core::arch::asm!("csrci mstatus, 8");
        core::arch::asm!("csrw 0x5d8, zero", "csrw 0x5e0, zero");
    }
    loop {
        // SAFETY: waiting with every interrupt masked.
        unsafe { core::arch::asm!("wfi") };
    }
}

/// Take the kernel's halt requests from now on, discarding one left over from
/// before a reset (as MediaTek's start-up does, `0x1402e`). MediaTek's firmware
/// also takes the watchdog's interrupt (37) into the same halt; we leave the
/// watchdog off.
pub fn take_halts() {
    use crate::regs::{gipc, irq as irqn};
    gipc::CLEAR.write(gipc::HALT);
    crate::irq::enable(irqn::HALT, halt);
}

pub fn feed() {
    core0::WDT_KICK.write(1);
}

#[embassy_executor::task]
pub async fn feeder() {
    loop {
        Timer::after_secs(FEED_SECONDS).await;
        feed();
    }
}
