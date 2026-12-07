//! Messages to and from the application processor (IPI) over the mailboxes.
//!
//! Each mailbox has 256 bytes of shared memory and a bit per "pin" in each
//! direction. Which message (IPI id) uses which mailbox, and how many words it
//! has, the kernel reads from the device tree (`send_table`, `recv_table` of
//! `scp@10500000`); from them it lays the pins out in each mailbox in table
//! order, two words to a pin index (`mbox_setup_pin_table`, 64-bit mode). The
//! tables below are the Jelly Star's, and the layout is computed the same way,
//! so both sides agree.
//!
//! A message is its words in the pin's slots, then its pin's bit raised. The
//! receiver copies the words and clears the bit; a sender must wait for the
//! bit to clear before it writes the slot again.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::irq;
use crate::regs::{irq as irqn, mbox};

/// An entry of a pin table: IPI id, mailbox, size in words.
#[derive(Clone, Copy)]
pub struct Entry {
    pub id: u8,
    pub mbox: u8,
    pub words: u8,
}

const fn e(id: u8, mbox: u8, words: u8) -> Entry {
    Entry { id, mbox, words }
}

/// The kernel's `send_table`: messages to us.
pub const TO_SCP: &[Entry] = &[
    e(0, 0, 9),   // audio voice wake-up
    e(3, 1, 2),   // modem link (CCCI)
    e(4, 1, 1),   // set clock
    e(5, 1, 2),   // sleep control
    e(6, 1, 1),   // test
    e(26, 1, 9),  // ultrasound
    e(29, 2, 16), // sensor control
    e(31, 2, 7),  // sensor notify
    e(41, 2, 2),  // debug command
    e(14, 3, 1),  // set clock, core 1
    e(15, 3, 2),  // sleep control, core 1
    e(16, 3, 1),  // test, core 1
    e(17, 3, 6),  // logger control
    e(18, 3, 2),  // SCP control
];

/// The kernel's `recv_table`: messages from us (and acknowledgements).
pub const FROM_SCP: &[Entry] = &[
    e(1, 0, 2),   // voice wake-up acknowledgement
    e(2, 0, 26),  // voice wake-up
    e(7, 1, 2),   // modem link (CCCI)
    e(8, 1, 10),  // error information
    e(9, 1, 1),   // ready
    e(10, 1, 2),  // RAM dump
    e(27, 1, 2),  // ultrasound acknowledgement
    e(28, 1, 5),  // ultrasound
    e(5, 1, 1),   // sleep control acknowledgement
    e(30, 2, 2),  // sensor control
    e(32, 2, 7),  // sensor notify
    e(42, 2, 8),  // speaker protection
    e(20, 3, 10), // error information, core 1
    e(21, 3, 6),  // logger control
    e(22, 3, 1),  // ready, core 1
    e(23, 3, 2),  // RAM dump, core 1
    e(15, 3, 1),  // sleep control acknowledgement, core 1
];

pub mod id {
    /// The modem link (CCCI): from the kernel, and to it.
    pub const CCCI_IN: u8 = 3;
    pub const CCCI_OUT: u8 = 7;
    pub const SET_CLOCK: u8 = 4;
    pub const SLEEP: u8 = 5;
    pub const ERROR_INFO: u8 = 8;
    pub const READY: u8 = 9;
    pub const SENSOR_CTRL_IN: u8 = 29;
    pub const SENSOR_CTRL_OUT: u8 = 30;
    pub const SENSOR_NOTIFY_IN: u8 = 31;
    pub const SENSOR_NOTIFY_OUT: u8 = 32;
    pub const LOGGER: u8 = 17;
}

/// Where a pin lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub mbox: usize,
    /// First word of its slot.
    pub word: usize,
    /// Its bit in the mailbox's status registers.
    pub bit: usize,
    pub words: usize,
}

/// The pins of mailbox `m`, both directions, in the kernel's order.
const fn layout(m: usize, outgoing: bool, id: u8) -> Option<Pin> {
    let (mut last_ofs, mut last_idx, mut last_slot, mut last_sz) = (0, 0, 0, 0);
    let mut table = 0;
    while table < 2 {
        let entries = if table == 0 { TO_SCP } else { FROM_SCP };
        let mut i = 0;
        while i < entries.len() {
            let entry = entries[i];
            if entry.mbox as usize == m {
                let word = last_ofs + last_slot;
                let bit = last_idx + last_sz;
                if entry.id == id && (table == 1) == outgoing {
                    return Some(Pin { mbox: m, word, bit, words: entry.words as usize });
                }
                last_idx = bit;
                last_sz = (entry.words as usize).div_ceil(2);
                last_ofs = last_sz * 2;
                last_slot = last_idx * 2;
            }
            i += 1;
        }
        table += 1;
    }
    None
}

const fn find(outgoing: bool, id: u8) -> Pin {
    let mut m = 0;
    while m < mbox::COUNT {
        if let Some(pin) = layout(m, outgoing, id) {
            return pin;
        }
        m += 1;
    }
    panic!("no such pin");
}

/// The pin of message `id` from us to the kernel.
pub const fn outgoing(id: u8) -> Pin {
    find(true, id)
}

/// The pin of message `id` from the kernel to us.
pub const fn incoming(id: u8) -> Pin {
    find(false, id)
}

const _: () = {
    let ready = outgoing(id::READY);
    assert!(ready.mbox == 1 && ready.bit == 15 && ready.word == 30);
    let info = outgoing(id::ERROR_INFO);
    assert!(info.bit == 10 && info.word == 20);
};

/// The mailboxes' shared memory, in SRAM.
#[repr(C, align(256))]
struct Memory(UnsafeCell<[[u32; mbox::BYTES / 4]; mbox::COUNT]>);

// SAFETY: each pin's words belong to one side at a time, as its bit says.
unsafe impl Sync for Memory {}

#[unsafe(link_section = ".mbox")]
static MEMORY: Memory = Memory(UnsafeCell::new([[0; mbox::BYTES / 4]; mbox::COUNT]));

/// The words of a mailbox the application processor can reach: its window is
/// 128 bytes, repeated over the 256 the kernel lays pins out in, so word `n`
/// and word `n + 32` are the same word.
const VISIBLE_WORDS: usize = 32;

fn slot(m: usize, word: usize) -> *mut u32 {
    // SAFETY: in bounds; callers keep to the pins' ownership.
    unsafe { (MEMORY.0.get() as *mut u32).add(m * mbox::BYTES / 4 + word % VISIBLE_WORDS) }
}

#[derive(Debug)]
pub struct Busy;

/// System configuration `+0x90`: bit 0 raises the SCP-to-SPM interrupt.
const SCP_TO_SPM_SET: usize = 0x7002_4090;


/// Send `data` as message `id`, if the kernel has taken the last one.
pub fn try_send(id: u8, data: &[u32]) -> Result<(), Busy> {
    let pin = outgoing(id);
    critical_section::with(|_| {
        if mbox::outgoing(pin.mbox).read() & (1 << pin.bit) != 0 {
            return Err(Busy);
        }
        for (i, &word) in data.iter().take(pin.words).enumerate() {
            // SAFETY: the pin is ours until we raise it.
            unsafe { slot(pin.mbox, pin.word + i).write_volatile(word) };
        }
        core::sync::atomic::fence(Ordering::SeqCst);
        // As MediaTek's send (its 0x3344, calling 0xda00): raise the SCP-to-SPM
        // signal too, which wakes the application processor to take the
        // message at once; the kernel clears it (SCP_TO_SPM_REG, +0x94) after
        // reading. Without it an idle application processor took the message
        // only when something else woke it, and the hub, which must not sleep
        // deeply while a message is unread, stayed awake meanwhile.
        crate::regs::Reg(SCP_TO_SPM_SET).modify(|v| v | 1);
        mbox::outgoing(pin.mbox).write(1 << pin.bit);
        SENT.signal(());
        Ok(())
    })
}

/// Send `data` as message `id`, waiting for the kernel to take the last one.
pub async fn send(id: u8, data: &[u32]) {
    while try_send(id, data).is_err() {
        embassy_time::Timer::after_micros(200).await;
    }
}

/// Pins raised again because the kernel had left them unread.
pub static RERAISED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Every 100 ms while any of our pins is up, raise again those still up since
/// the last look: now and then the kernel never services one (its interrupt
/// lost?), and the message stays unread for good, and every later one behind
/// it. Asleep while nothing is outstanding.
#[embassy_executor::task]
pub async fn watch_pins() {
    let mut seen = [0u32; mbox::COUNT];
    loop {
        SENT.wait().await;
        loop {
            embassy_time::Timer::after_millis(100).await;
            let mut any = false;
            for (m, last) in seen.iter_mut().enumerate() {
                let pins = mbox::outgoing(m).read();
                let stuck = pins & *last;
                // Not while the kernel is suspended: the raised pin already
                // woke it once, and each raise would wake it again.
                if stuck != 0 && !crate::hub::masked() {
                    RERAISED.fetch_add(1, Ordering::Relaxed);
                    mbox::outgoing(m).write(stuck);
                }
                *last = pins;
                any |= pins != 0;
            }
            if !any {
                break;
            }
        }
    }
}

/// Raised by every send: wakes `watch_pins`.
static SENT: embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, ()> =
    embassy_sync::signal::Signal::new();

/// A message from the kernel.
#[derive(Clone, Copy)]
pub struct Message {
    pub id: u8,
    pub words: [u32; 16],
    pub len: usize,
    /// When it arrived, in our nanoseconds: taken in the interrupt, since the
    /// task that handles it may get to it much later.
    pub received_ns: u64,
}

/// Messages from the kernel, in order of arrival.
pub static INBOX: Channel<CriticalSectionRawMutex, Message, 32> = Channel::new();
/// Messages dropped because the inbox was full.
pub static DROPPED: AtomicU32 = AtomicU32::new(0);

fn receive(m: usize) {
    let pending = mbox::incoming(m).read();
    for entry in TO_SCP.iter().filter(|e| e.mbox as usize == m) {
        let pin = incoming(entry.id);
        if pending & (1 << pin.bit) == 0 {
            continue;
        }
        let mut message = Message { id: entry.id, words: [0; 16], len: pin.words, received_ns: crate::hub::now_ns() };
        for i in 0..pin.words {
            // SAFETY: the pin is ours until we clear it.
            message.words[i] = unsafe { slot(m, pin.word + i).read_volatile() };
        }
        if INBOX.try_send(message).is_err() {
            DROPPED.fetch_add(1, Ordering::Relaxed);
        }
    }
    mbox::incoming(m).write(pending);
}

/// Let the application processor write the mailboxes' memory, as MediaTek's
/// firmware does.
fn open_memory() {
    use crate::regs::l2tcm;
    l2tcm::boundary(0).write(0xb_2000);
    l2tcm::boundary(1).write(0xb_4000);
    l2tcm::boundary(2).write(0xb_4000);
    l2tcm::permission(0).write(0x5455_0504);
    l2tcm::permission(1).write(0x5255_0500);
    l2tcm::permission(2).write(0x5255_0504);
    l2tcm::ENABLE.write(7);
}

pub fn init() {
    open_memory();
    for m in 0..mbox::COUNT {
        mbox::init(m).write(slot(m, 0) as u32);
    }
    const HANDLERS: [fn(); mbox::COUNT] = [|| receive(0), || receive(1), || receive(2), || receive(3)];
    for (m, handler) in HANDLERS.into_iter().enumerate() {
        irq::enable(irqn::MBOX0 + m, handler);
    }
}
