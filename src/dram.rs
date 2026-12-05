//! The application processor's DRAM, through one of the SCP's 256 MB windows.
//!
//! `0x700a_506c` holds the windows at SCP `0xc000_0000` to `0xffff_ffff`; its
//! low 7 bits name the 256 MB of DRAM that window C shows (the physical address
//! shifted right by 28), as MediaTek's firmware sets them. The buffers the kernel
//! shares with us (sensor rings, logger, modem link) are all at `0x8xxx_xxxx`.

use crate::regs::Reg;

const WINDOWS_CDEF: Reg = Reg(0x700a_506c);
const WINDOW_C: usize = 0xc000_0000;

/// The SCP address of physical address `pa`, mapping its 256 MB if needed.
pub fn map(pa: u32) -> usize {
    let top = pa >> 28;
    critical_section::with(|_| {
        if WINDOWS_CDEF.read() & 0x7f != top {
            WINDOWS_CDEF.modify(|v| (v & !0x7f) | top);
        }
    });
    WINDOW_C | (pa & 0x0fff_ffff) as usize
}

pub fn read32(addr: usize) -> u32 {
    // SAFETY: an address `map` returned, in a buffer the kernel shares.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

pub fn write32(addr: usize, value: u32) {
    // SAFETY: as above.
    unsafe { core::ptr::write_volatile(addr as *mut u32, value) }
}

/// A ring the kernel set up (`struct share_mem_base`): read and write
/// positions in bytes, the buffer's size and the item size, then the items.
/// We write; the kernel reads up to the position we tell it.
pub struct Ring {
    base: usize,
}

impl Ring {
    pub fn new(pa: u32) -> Self {
        Ring { base: map(pa) }
    }

    pub fn read_position(&self) -> u32 {
        self.rp()
    }

    fn rp(&self) -> u32 {
        read32(self.base)
    }
    fn wp(&self) -> u32 {
        read32(self.base + 4)
    }
    pub fn size(&self) -> u32 {
        read32(self.base + 8)
    }
    pub fn item_size(&self) -> u32 {
        read32(self.base + 12)
    }

    /// Start again from the beginning (the kernel resets its reader too).
    pub fn reset(&mut self) {
        write32(self.base + 4, 0);
    }

    /// Append one item; the new write position, or None if full or malformed.
    pub fn push(&mut self, item: &[u32]) -> Option<u32> {
        let (size, len) = (self.size(), (item.len() * 4) as u32);
        if size == 0 || len != self.item_size() || size % len != 0 {
            return None;
        }
        let (rp, wp) = (self.rp(), self.wp());
        if (wp + len) % size == rp {
            return None;
        }
        for (i, &word) in item.iter().enumerate() {
            write32(self.base + 16 + wp as usize + 4 * i, word);
        }
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        let wp = (wp + len) % size;
        write32(self.base + 4, wp);
        Some(wp)
    }
}
