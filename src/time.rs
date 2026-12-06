//! Embassy's time driver on the SCP's general-purpose timers.
//!
//! Timer 0 runs free from the 32 kHz clock, which keeps running while the SCP
//! sleeps: it counts down from 0xffff_ffff and interrupts when it wraps (every
//! 36 hours), so the time is the wraps in the high word and the count in the
//! low. Timer 1 is the alarm: loaded with the ticks to the next deadline, it
//! interrupts when it reaches zero. One tick is 1/32768 s.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::irq;
use crate::regs::{clk, irq as irqn, timer};

const CLOCK: usize = 0;
const ALARM: usize = 1;

struct Timers {
    wraps: AtomicU32,
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: Timers = Timers {
    wraps: AtomicU32::new(0),
    queue: Mutex::new(RefCell::new(Queue::new())),
});

fn stop(n: usize) {
    timer::enable(n).modify(|v| v & !timer::EN);
    timer::irq_ctrl(n).modify(|v| v & !timer::IRQ_EN);
    timer::irq_ctrl(n).modify(|v| v | timer::IRQ_CLR);
}

fn start(n: usize, ticks: u32) {
    stop(n);
    timer::reset_value(n).write(ticks);
    timer::irq_ctrl(n).modify(|v| v | timer::IRQ_EN);
    timer::enable(n).modify(|v| v | timer::EN);
}

pub fn init() {
    // As MediaTek's start-up (0x24412): CSR 0xbc0 = 3 after clearing the cycle
    // and instruction counters; it appears to let them count.
    crate::csr_write!(0xbc0, 3);
    clk::CG.modify(|v| v | clk::CG_TIMER_MCLK | clk::CG_TIMER_BCLK);
    // Gate 6 (EC's CG_AP2P_MCLK), open in MediaTek's firmware (its gates read
    // 0x078f005f): the bridge to the application processor's side, which the
    // DRAM windows go through.
    clk::CG.write(1 << 6);
    // All six on the 32 kHz clock, as MediaTek's firmware leaves them: the
    // unused ones come up selecting 26 MHz (0x10), which may hold that clock.
    for n in 0..6 {
        stop(n);
        timer::enable(n).modify(|v| (v & !timer::CLK_MASK) | timer::CLK_32K);
    }
    irq::enable(irqn::TIMER0 + CLOCK, on_clock);
    irq::enable(irqn::TIMER0 + ALARM, on_alarm);
    start(CLOCK, u32::MAX);
}

fn on_clock() {
    timer::irq_ctrl(CLOCK).modify(|v| v | timer::IRQ_CLR);
    DRIVER.wraps.fetch_add(1, Ordering::Relaxed);
}

fn on_alarm() {
    stop(ALARM);
    critical_section::with(|cs| DRIVER.arm(cs));
}

impl Timers {
    /// Program the alarm for the queue's next deadline, waking what is due.
    fn arm(&self, cs: critical_section::CriticalSection) {
        let mut queue = self.queue.borrow_ref_mut(cs);
        loop {
            let now = self.now();
            let next = queue.next_expiration(now);
            if next == u64::MAX {
                stop(ALARM);
                return;
            }
            // The queue has woken everything due by `now`, so `next` is later.
            let ticks = (next - now).min(u64::from(u32::MAX)) as u32;
            start(ALARM, ticks.max(1));
            // If the deadline passed while we programmed the timer, go round again.
            if self.now() < next {
                return;
            }
        }
    }
}

/// Reads of the clock's count that disagreed with the next.
pub static UNSTABLE_READS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

impl Driver for Timers {
    fn now(&self) -> u64 {
        critical_section::with(|_| {
            // The count runs on the 32 kHz clock: a read can catch it changing,
            // or, just after deep sleep, stale. Read until two reads agree, or
            // differ by one tick.
            let mut count = timer::current(CLOCK).read();
            for _ in 0..8 {
                let again = timer::current(CLOCK).read();
                if count.wrapping_sub(again) <= 1 {
                    count = again;
                    break;
                }
                UNSTABLE_READS.fetch_add(1, Ordering::Relaxed);
                count = again;
            }
            let mut wraps = self.wraps.load(Ordering::Relaxed);
            // A wrap whose interrupt has not been handled yet: the count has
            // started again from the top.
            if timer::irq_ctrl(CLOCK).read() & timer::IRQ_STATUS != 0 && count > u32::MAX / 2 {
                wraps += 1;
            }
            (u64::from(wraps) << 32) | u64::from(u32::MAX - count)
        })
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            if self.queue.borrow_ref_mut(cs).schedule_wake(at, waker) {
                self.arm(cs);
            }
        })
    }
}

/// Wait at least `micros` microseconds without interrupts or the executor:
/// for clock changes, where nothing else may run. Counts 32 kHz ticks.
#[track_caller]
pub fn spin_micros(micros: u32) {
    let ticks = micros.div_ceil(30) + 1;
    let start = timer::current(CLOCK).read();
    // Bounded: the 32 kHz count has been seen to stop (docs/HARDWARE.md,
    // "Timers"), and an unbounded wait then hangs the hub until the kernel
    // resets it. The bound is in core cycles, generous: 16000 per microsecond
    // (the cycle counter has been seen to run faster than the core's nominal
    // clock), plus two 32 kHz ticks for the wait's rounding.
    let start_cycles = crate::csr_read!(0xb00);
    let limit = 16_000u32.saturating_mul(micros.max(1) + 60);
    while start.wrapping_sub(timer::current(CLOCK).read()) < ticks {
        if crate::csr_read!(0xb00).wrapping_sub(start_cycles) > limit {
            CLOCK_STALLS.fetch_add(1, Ordering::Relaxed);
            let caller = core::panic::Location::caller();
            STALL_AT.store(
                caller.line() | (u32::from(caller.file().as_bytes().get(4).copied().unwrap_or(0)) << 24),
                Ordering::Relaxed,
            );
            STALL_STATE.store(
                (timer::enable(CLOCK).read() & 0xffff) << 16 | (timer::irq_ctrl(CLOCK).read() & 0xffff),
                Ordering::Relaxed,
            );
            return;
        }
    }
}

/// Waits cut short because the 32 kHz count did not move.
pub static CLOCK_STALLS: AtomicU32 = AtomicU32::new(0);
/// Where the last stalled wait was: its line, and in the top byte the first
/// letter of its file's name (after "src/").
pub static STALL_AT: AtomicU32 = AtomicU32::new(0);
/// Timer 0's enable (high half) and interrupt control (low half) at the last.
pub static STALL_STATE: AtomicU32 = AtomicU32::new(0);

/// The 32 kHz clock's raw count, counting up: for measuring short spans.
pub fn ticks() -> u32 {
    u32::MAX - timer::current(CLOCK).read()
}
