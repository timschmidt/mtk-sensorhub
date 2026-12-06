//! The modem's link to the SCP (CCCI over shared memory, "CCISM"), as much of it
//! as MediaTek's firmware serves (its task "CC_I", 0xb000-0xc100; see
//! docs/HARDWARE.md, "The modem link"). The kernel hands us a region of the
//! modem's shared memory; we lay one ring buffer out in it and say it is ready,
//! after which the kernel tells the modem (CCISM_SHM_INIT_DONE). MediaTek's
//! firmware has no user of the channels beyond logging and an echo test, so
//! what the modem sends is taken off the ring and dropped.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::dram;
use crate::ipi::{self, Message};
use crate::irq;
use crate::regs::Reg;

/// Kernel to SCP (`enum ccci_ipi_op_id`).
mod op {
    pub const SCP_STATE: u16 = 0;
    pub const MD_STATE: u16 = 1;
    pub const SHM_INIT: u16 = 2;
    pub const SHM_RESET: u16 = 3;
    pub const ASSERT_TEST: u16 = 8;
}

/// Our states, as the kernel names them (`SCP_CCCI_STATE_*`).
mod state {
    pub const BOOTING: u32 = 1;
    pub const RBREADY: u32 = 2;
    pub const STOP: u32 = 3;
}

/// The ring (the kernel's `struct ccci_ringbuf`): header words, then the
/// control block (modem-to-us read, write, length; us-to-modem read, write,
/// length), the two buffers, and footer words.
const HEADER: u32 = 0xee00_00ee;
const FOOTER: u32 = 0xff00_00ff;
const RX_LENGTH: u32 = 0x4000;
const TX_LENGTH: u32 = 0x400;
const RX_READ: usize = 0x08;
const RX_WRITE: usize = 0x0c;
const RX_LEN: usize = 0x10;
const TX_READ: usize = 0x14;
const TX_WRITE: usize = 0x18;
const TX_LEN: usize = 0x1c;
const END: usize = 0x20 + (RX_LENGTH + TX_LENGTH) as usize;

/// The CCIF2 channel registers as the SCP sees the application processor's
/// side of them: the channel that fired, and its acknowledgement.
const CCIF_RCHNUM: Reg = Reg(0x6023_c010);
const CCIF_ACK: Reg = Reg(0x6023_c014);
/// The SCP's interrupt for CCIF2 (MediaTek's group 4).
const IRQ_CCIF: usize = 34;

/// The ring, as an SCP address (0 until the kernel has sent it).
static RING: AtomicU32 = AtomicU32::new(0);
/// Messages from the modem dropped, interrupts taken, the modem's last state.
pub static DRAINED: AtomicU32 = AtomicU32::new(0);
pub static INTERRUPTS: AtomicU32 = AtomicU32::new(0);
pub static MD_STATE: AtomicU32 = AtomicU32::new(u32::MAX);

pub fn init() {
    irq::enable(IRQ_CCIF, on_ccif);
}

fn on_ccif() {
    INTERRUPTS.fetch_add(1, Ordering::Relaxed);
    let channels = CCIF_RCHNUM.read();
    CCIF_ACK.write(channels);
    drain();
}

/// Take whatever the modem wrote off the ring.
fn drain() {
    let base = RING.load(Ordering::Relaxed) as usize;
    if base == 0 {
        return;
    }
    let write = dram::read32(base + RX_WRITE);
    if write != dram::read32(base + RX_READ) && write < RX_LENGTH {
        dram::write32(base + RX_READ, write);
        DRAINED.fetch_add(1, Ordering::Relaxed);
    }
}

async fn reply(scp_state: u32) {
    // `{u16 md_id = 0, u16 op_id = SCP_STATE, u32 state}`.
    ipi::send(ipi::id::CCCI_OUT, &[u32::from(op::SCP_STATE) << 16, scp_state]).await;
}

/// Handle a message of the modem link; false if it is not one.
pub async fn handle(message: &Message) -> bool {
    if message.id != ipi::id::CCCI_IN {
        return false;
    }
    let (md, opcode, data) = (message.words[0] as u16, (message.words[0] >> 16) as u16, message.words[1]);
    if md != 0 {
        // Only the modem itself (MediaTek's second context is legacy C2K).
        return true;
    }
    match opcode {
        op::SHM_INIT => {
            let base = dram::map(data);
            for (offset, value) in [
                (0, HEADER),
                (4, HEADER),
                (RX_READ, 0),
                (RX_WRITE, 0),
                (RX_LEN, RX_LENGTH),
                (TX_READ, 0),
                (TX_WRITE, 0),
                (TX_LEN, TX_LENGTH),
                (END, FOOTER),
                (END + 4, FOOTER),
            ] {
                dram::write32(base + offset, value);
            }
            RING.store(base as u32, Ordering::Relaxed);
            crate::log!(42, data, "modem ring at {:x}", data);
            reply(state::RBREADY).await;
        }
        op::MD_STATE => {
            MD_STATE.store(data, Ordering::Relaxed);
            match data {
                0 => reply(state::STOP).await,
                2 => drain(),
                _ => {}
            }
        }
        op::SHM_RESET => {
            let base = RING.load(Ordering::Relaxed) as usize;
            if base != 0 {
                for offset in [RX_READ, RX_WRITE, TX_READ, TX_WRITE] {
                    dram::write32(base + offset, 0);
                }
            }
        }
        op::ASSERT_TEST => reply(state::BOOTING).await,
        _ => {}
    }
    true
}
