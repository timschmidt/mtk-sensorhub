//! What the firmware tells the outside world about itself.
//!
//! - General registers 6 and 7 of core 0, which Linux can read: the stage the
//!   firmware has reached, and after a fault its cause and address.
//! - Log lines, sent as the kernel's "error information" message: the kernel
//!   prints each one in its log as `[SCP] Error_info: context: <line>`, with two
//!   numbers before it. A line holds 31 bytes.

use core::fmt::{self, Write};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::ipi;
use crate::regs::core0;

const STAGE: crate::regs::Reg = core0::gpr(6);
const DETAIL: crate::regs::Reg = core0::gpr(7);

/// Interrupts other than the external one, and the last one's cause.
pub static OTHER_INTERRUPTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static LAST_OTHER_CAUSE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Record how far start-up has got: `0x5ca1_00nn`.
pub fn stage(n: u8) {
    STAGE.write(0x5ca1_0000 | u32::from(n));
}

/// What the previous run left in general registers 6 and 7: after a fault,
/// `0xdead_xxxx` (the cause) and the address.
pub fn previous() -> [u32; 2] {
    [STAGE.read(), DETAIL.read()]
}

pub fn clear() {
    STAGE.write(0);
    DETAIL.write(0);
}

/// A trap we cannot handle: record it and stop.
pub fn fault(mcause: u32, mepc: u32, mtval: u32) -> ! {
    STAGE.write(0xdead_0000 | (mcause & 0xffff));
    DETAIL.write(mepc);
    let _ = mtval;
    halt()
}

pub fn halt() -> ! {
    loop {
        // SAFETY: stop taking interrupts and sleep.
        unsafe { core::arch::asm!("csrci mstatus, 8", "wfi") };
    }
}

pub fn unexpected_irq(irq: usize) {
    let (word, mask) = (irq / 32, 1u32 << (irq % 32));
    crate::regs::intc::enable(word).modify(|v| v & !mask);
    crate::log!(2, irq as u32, "unexpected irq");
}

/// A log line: a kind, a number and up to 31 bytes of text.
pub struct Line {
    pub kind: u32,
    pub value: u32,
    pub text: [u8; 32],
    len: usize,
}

impl Line {
    pub fn new(kind: u32, value: u32) -> Self {
        Self { kind, value, text: [0; 32], len: 0 }
    }
}

impl Write for Line {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for &b in s.as_bytes() {
            if self.len < 31 {
                self.text[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}

pub static LOG: Channel<CriticalSectionRawMutex, Line, 32> = Channel::new();

/// Log a line, without waiting; dropped if the queue is full.
#[macro_export]
macro_rules! log {
    ($kind:expr, $value:expr, $($arg:tt)*) => {{
        let mut line = $crate::debug::Line::new($kind, $value);
        let _ = core::fmt::Write::write_fmt(&mut line, format_args!($($arg)*));
        let _ = $crate::debug::LOG.try_send(line);
    }};
}

/// Send log lines to the kernel, one at a time.
#[embassy_executor::task]
pub async fn logger() {
    loop {
        let line = LOG.receive().await;
        // Not while the kernel is suspended: each message wakes the phone
        // ("Resume caused by ... scp_mboxdev"), every 20 s for the status
        // lines alone. Hold the line until it resumes.
        while crate::hub::masked() {
            crate::hub::UNMASKED.wait().await;
        }
        let mut words = [0u32; 10];
        words[0] = line.kind;
        words[1] = line.value;
        for (i, chunk) in line.text.chunks(4).enumerate() {
            words[2 + i] = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        }
        ipi::send(ipi::id::ERROR_INFO, &words).await;
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    STAGE.write(0xdead_beef);
    DETAIL.write(info.location().map_or(0, |l| l.line()));
    halt()
}
