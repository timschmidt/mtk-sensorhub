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
    irq::enable_in(irqn::CLOCK, on_wake, irq::WAKE_GROUP);
}

/// Clock control `+0xf0` bit 0, armed before deep sleep; `+0xf8` bit 0
/// enables (and acknowledges) the wake-up interrupt.
const WAKE_ARM: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0xf0);
const WAKE_ACK: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0xf8);
/// Wake-ups from deep sleep the clock controller reported.
pub static DEEP_WAKES: AtomicU32 = AtomicU32::new(0);

/// The clock controller's interrupt after deep sleep: as MediaTek's handler
/// (0x9bd4), acknowledge and disarm.
fn on_wake() {
    DEEP_WAKES.fetch_add(1, Ordering::Relaxed);
    WAKE_ACK.modify(|v| v | 1);
    WAKE_ARM.modify(|v| v & !1);
}

/// MediaTek's sleep handshake (its code at `0x95ae` and `0x967c`): before
/// `wfi`, request sleep with clock control `+0x34` bit 0 and wait for bit 30 of
/// `+0x9c`; after waking, withdraw the request.
const SLEEP_REQUEST: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0x34);
const SLEEP_STATUS: crate::regs::Reg = crate::regs::Reg(crate::regs::clk::BASE + 0x9c);
pub static SLEEP_ACKS: AtomicU32 = AtomicU32::new(0);
pub static SLEEP_TIMEOUTS: AtomicU32 = AtomicU32::new(0);

/// Whether the last `before_sleep` asked for deep sleep.
static REQUESTED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Waits spent awake because the kernel held an awake lock or forbade sleep.
pub static HELD_AWAKE: AtomicU32 = AtomicU32::new(0);
/// Waits kept out of deep sleep because a message of ours was still unread.
pub static UNREAD_HOLDS: AtomicU32 = AtomicU32::new(0);
/// The last unread pins seen: mailbox << 24 | pins.
pub static UNREAD_PINS: AtomicU32 = AtomicU32::new(0);
static UNREAD_SINCE_MS: AtomicU32 = AtomicU32::new(u32::MAX);
const CONTROL_REPLY_HOLD_MS: u32 = 100;
/// How long to look for our messages being taken before deciding: 2 ms.
const UNREAD_POLLS: u32 = 40;
const UNREAD_POLL_US: u32 = 50;

/// For experiments: make the sleep request even under an awake lock.
const EXPERIMENT_ALWAYS_REQUEST: bool = false;

/// Whether the last `before_sleep` took the core's clock gating off.
static UNGATED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
const MCTREN_CLOCK_GATING: u32 = 1 << 7;
const LOCAL_WAKE: u32 = 0xff03_0000;

pub fn before_sleep() {
    REQUESTED.store(false, Ordering::Relaxed);
    UNGATED.store(false, Ordering::Relaxed);
    if !crate::clock::PERIPHERALS_ON_OSCILLATOR.load(Ordering::Relaxed) {
        return;
    }
    let gated = crate::clock::CLOCK_GATED.load(Ordering::Relaxed);
    // While the kernel holds an awake lock it may be reading our registers, and
    // a block whose clock has stopped stalls its bus: no deep sleep then, nor
    // while the kernel's sleep control forbids it.
    // Nor while a message of ours is unread: the kernel reads the mailboxes
    // (SRAM) without waking us first (its receive side has no awake lock), and
    // in deep sleep it read zeros, which poisoned its clock filter.
    // A control reply the kernel no longer waits for (it gives up after
    // 100 ms) may stay unread for good (seen once jellystar-iio was unloaded):
    // it holds deep sleep off for at most CONTROL_REPLY_HOLD_MS. Everything
    // else the kernel reads in its interrupt handler, sooner or later, and
    // holds it off until read.
    let reply = crate::ipi::outgoing(crate::ipi::id::SENSOR_CTRL_OUT);
    // The kernel takes a message within a fraction of a millisecond, but its
    // taking it does not interrupt us: rather than wait for the next timer in
    // a light sleep, look again for a little while.
    for _ in 0..UNREAD_POLLS {
        let pending = (0..crate::regs::mbox::COUNT).any(|m| {
            let mut pins = crate::regs::mbox::outgoing(m).read();
            if m == reply.mbox {
                pins &= !(1 << reply.bit);
            }
            pins != 0
        });
        if !pending {
            break;
        }
        crate::time::spin_micros(UNREAD_POLL_US);
    }
    let now_ms = (crate::hub::now_ns() / 1_000_000) as u32;
    let mut raised = 0;
    let mut reply_raised = false;
    for m in 0..crate::regs::mbox::COUNT {
        let mut pins = crate::regs::mbox::outgoing(m).read();
        if m == reply.mbox && pins & (1 << reply.bit) != 0 {
            reply_raised = true;
            pins &= !(1 << reply.bit);
        }
        if pins != 0 {
            raised = (m as u32) << 24 | pins & 0xff_ffff;
        }
    }
    let reply_held = if reply_raised {
        let since = UNREAD_SINCE_MS.load(Ordering::Relaxed);
        if since == u32::MAX {
            UNREAD_SINCE_MS.store(now_ms, Ordering::Relaxed);
            true
        } else {
            now_ms.wrapping_sub(since) < CONTROL_REPLY_HOLD_MS
        }
    } else {
        UNREAD_SINCE_MS.store(u32::MAX, Ordering::Relaxed);
        false
    };
    let unread = raised != 0 || reply_held;
    if unread {
        UNREAD_HOLDS.fetch_add(1, Ordering::Relaxed);
        UNREAD_PINS.store(raised, Ordering::Relaxed);
    }
    let allowed = EXPERIMENT_ALWAYS_REQUEST
        || (AWAKE.load(Ordering::Relaxed) <= 0 && crate::system::SLEEP_ALLOWED.load(Ordering::Relaxed) && !unread);
    let acknowledged = allowed && request_sleep();
    if !allowed {
        HELD_AWAKE.fetch_add(1, Ordering::Relaxed);
    }
    if !gated {
        return;
    }
    if acknowledged {
        // With the core's clock gated, ordinary delivery is off while it
        // waits, as MediaTek's idle path has it (0x9474-0x9480).
        // SAFETY: the VIC's per-group delivery; restored in `after_sleep`.
        unsafe { core::arch::asm!("csrw 0x5e0, zero") };
        // Only the clock controller's group may wake the core (MediaTek's
        // 0x9474): the others are delivered once it is properly awake.
        // SAFETY: restored in `after_sleep`.
        unsafe { core::arch::asm!("csrw 0x5d8, {0}", in(reg) 1u32 << crate::irq::WAKE_GROUP) };
        // MediaTek's firmware runs with interrupt causes 16, 17 and 24-31
        // enabled too (mie 0xff030888): perhaps how a clock-gated core wakes.
        // Only around the wait, with interrupts masked anyway.
        // SAFETY: cleared in `after_sleep` before interrupts are taken again.
        unsafe { core::arch::asm!("csrs mie, {0}", in(reg) LOCAL_WAKE) };
        // Arm the wake-up (MediaTek's 0x94c0); `on_wake` disarms it.
        WAKE_ARM.modify(|v| v | 1);
        // The I-cache seems to lose its contents in clock-gated sleep while
        // keeping its lines valid (the first fetch after waking read garbage;
        // without the cache it did not): empty it first.
        crate::cache::op(crate::cache::INVALIDATE_ICACHE);
    } else {
        // A gated `wfi` without the sleep request faulted on waking (its first
        // fetch, at the trap vector, read garbage): wait ungated instead.
        // SAFETY: MCTREN's clock gating; restored in `after_sleep`.
        unsafe { core::arch::asm!("csrc 0x7c0, {0}", in(reg) MCTREN_CLOCK_GATING) };
        UNGATED.store(true, Ordering::Relaxed);
    }
}

/// MediaTek's sleep request: true once the clock controller acknowledges it.
fn request_sleep() -> bool {
    REQUESTED.store(true, Ordering::Relaxed);
    SLEEP_REQUEST.modify(|v| v | 1);
    for _ in 0..50_000 {
        if SLEEP_STATUS.read() & (1 << 30) != 0 {
            SLEEP_ACKS.fetch_add(1, Ordering::Relaxed);
            return true;
        }
    }
    SLEEP_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
    false
}

pub fn after_sleep() {
    if UNGATED.load(Ordering::Relaxed) {
        // SAFETY: as in `before_sleep`.
        unsafe { core::arch::asm!("csrs 0x7c0, {0}", in(reg) MCTREN_CLOCK_GATING) };
    } else if crate::clock::CLOCK_GATED.load(Ordering::Relaxed) {
        // SAFETY: as in `before_sleep`.
        unsafe { core::arch::asm!("csrw 0x5e0, {0}", in(reg) u32::MAX) };
        // SAFETY: as in `before_sleep`.
        unsafe { core::arch::asm!("csrw 0x5d8, {0}", in(reg) u32::MAX) };
        // SAFETY: as in `before_sleep`.
        unsafe { core::arch::asm!("csrc mie, {0}", in(reg) LOCAL_WAKE) };
    }
    if REQUESTED.load(Ordering::Relaxed) {
        SLEEP_REQUEST.modify(|v| v & !1);
    }
}
