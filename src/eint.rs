//! The SCP's external interrupt controller (EINT), at `0x7002_d000`: pins of
//! the phone routed to the hub, such as the SH5001's interrupt (line 2 in
//! MediaTek's configuration). Its layout, from MediaTek's driver (`0x2010`-
//! `0x2318`), per 32 lines: status `+0x000`, acknowledge `+0x040`, mask set
//! `+0x0c0` and clear `+0x100`, level `+0x180` and edge `+0x1c0`, active high
//! `+0x340` and low `+0x380`, enable for the SCP's domain `+0x400`. Its
//! interrupt is the SCP's 6.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::irq;
use crate::regs::{Reg, irq as irqn};

const BASE: usize = 0x7002_d000;
const fn reg(offset: usize, line: usize) -> Reg {
    Reg(BASE + offset + 4 * (line / 32))
}
const fn bit(line: usize) -> u32 {
    1 << (line % 32)
}

/// Lines that fired and have not been taken yet.
static PENDING: AtomicU32 = AtomicU32::new(0);
/// Interrupts taken, for the log.
pub static COUNT: AtomicU32 = AtomicU32::new(0);
/// The lines that fired, ever, for the log.
pub static SEEN: AtomicU32 = AtomicU32::new(0);
static WAKER: embassy_sync::waitqueue::AtomicWaker = embassy_sync::waitqueue::AtomicWaker::new();

fn on_eint() {
    let fired = reg(0x000, 0).read();
    // A level interrupt keeps asserting until its source is served: mask the
    // line until the task that owns it has done so.
    reg(0x0c0, 0).write(fired);
    reg(0x040, 0).write(fired);
    PENDING.fetch_or(fired, Ordering::Relaxed);
    SEEN.fetch_or(fired, Ordering::Relaxed);
    COUNT.fetch_add(1, Ordering::Relaxed);
    WAKER.wake();
}

pub fn init() {
    reg(0x0c0, 0).write(u32::MAX);
    reg(0x040, 0).write(u32::MAX);
    irq::enable(irqn::EINT, on_eint);
}

/// Take `line` as a level interrupt, active high or low, and unmask it.
pub fn enable(line: usize, active_high: bool) {
    reg(0x400, line).modify(|v| v | bit(line));
    reg(0x180, line).write(bit(line));
    reg(if active_high { 0x340 } else { 0x380 }, line).write(bit(line));
    reg(0x040, line).write(bit(line));
    reg(0x100, line).write(bit(line));
}

pub fn disable(line: usize) {
    reg(0x0c0, line).write(bit(line));
}

/// Unmask `line` again once its source has been served.
pub fn rearm(line: usize) {
    reg(0x040, line).write(bit(line));
    reg(0x100, line).write(bit(line));
}

/// Wait until `line` fires.
pub async fn wait(line: usize) {
    core::future::poll_fn(|cx| {
        WAKER.register(cx.waker());
        if PENDING.fetch_and(!bit(line), Ordering::Relaxed) & bit(line) != 0 {
            core::task::Poll::Ready(())
        } else {
            core::task::Poll::Pending
        }
    })
    .await
}

/// The raw status of the first 32 lines, for the log.
pub fn status() -> u32 {
    reg(0x000, 0).read()
}
