//! Caches and the memory protection unit, as MediaTek's firmware sets them
//! (its table at 0x73d70) and ChromiumOS EC's `cache_init` programs them:
//! SRAM code and data cached; what others share with us (the mailboxes, the
//! registers, the DRAM window with the kernel's rings) uncached.

use crate::regs::csr;
use crate::{csr_set, csr_write};

const MPU_ENTRY_EN: u16 = 0x9c0;

/// Attributes of an MPU entry, in its low CSR with the start address.
const R: u32 = 1 << 6;
const W: u32 = 1 << 7;
const C: u32 = 1 << 8;
const B: u32 = 1 << 9;

const MCTREN_ICACHE: u32 = 1 << 0;
const MCTREN_DCACHE: u32 = 1 << 1;
const MCTREN_BTB: u32 = 1 << 4;
const MCTREN_RAS: u32 = 1 << 5;
const MCTREN_MPU: u32 = 1 << 8;
/// The tightly coupled memory ports, on in MediaTek's firmware (its MCTREN
/// reads 0x15ff after waking, read from the running firmware).
const MCTREN_ITCM: u32 = 1 << 2;
const MCTREN_DTCM: u32 = 1 << 3;
/// Bits 10 and 12, unnamed: MediaTek's platform start-up sets them with the
/// branch predictors (`MCTREN` |= `0x1430`, its code at `0x242e6`, called first
/// thing at `0x22b9e`).
#[allow(dead_code)]
const MCTREN_UNKNOWN: u32 = (1 << 10) | (1 << 12);

/// (start, end, attributes)
const ENTRIES: [(u32, u32, u32); 5] = [
    (0x0000_0000, 0x000b_2000, R | W | C | B),
    (0x000b_2000, 0x000b_4000, R | W),
    (0x6000_0000, 0x6130_0000, R | W),
    (0x7000_0000, 0x7010_0000, R | W),
    (0xc000_0000, 0xd000_0000, R | W),
];

/// A cache operation (EC's encoding): `op` in t0.
#[inline(always)]
pub fn op(op: u32) {
    // SAFETY: MediaTek's cache-maintenance instruction.
    unsafe { core::arch::asm!(".word (5 << 15) | 0x400f", in("t0") op) };
}

pub const INVALIDATE_ICACHE: u32 = 0x08;
pub const INVALIDATE_DCACHE: u32 = 0x18;
pub const FLUSH_DCACHE: u32 = 0x1c;
pub const BARRIER_ICACHE: u32 = 0x00;
pub const BARRIER_DCACHE: u32 = 0x10;

/// The TCM ports on, as MediaTek's firmware has them. They were off for a
/// while, blamed for reads of zeros that were the IMU's register page (see
/// docs/HARDWARE.md, "Why the TCM ports were off").
const TCM: bool = true;
/// Experiment: the D-cache on, as MediaTek's firmware has it.
const DCACHE: bool = false;
/// Experiment: MCTREN bits 10 and 12 as MediaTek's firmware has them.
const UNKNOWN_BITS: bool = false;
/// Experiment: run without the I-cache (deep-sleep wake faults).
const ICACHE: bool = true;

pub fn init() {
    init_mpu();
    csr_set!(csr::MCTREN, MCTREN_MPU);
    // EC's order: switch the caches on, then invalidate them (an operation on a
    // cache that is off does nothing, and it may come up holding garbage).
    // The D-cache stays off: a reset of the SCP leaves its lines in place while
    // the secure firmware restores SRAM beneath them, and the next run then
    // reads the last run's state (tasks already spawned, registers unwritten).
    // The I-cache is safe: the restored code is the same code.
    //
    // The caches keep their lines across resets and reboots, even the last
    // firmware's code, so the instructions between switching the I-cache on
    // and invalidating it may come from a stale line. `_icache_on` (boot.rs)
    // does both from a fixed place whose bytes never change, which no firmware
    // runs with the cache on otherwise. (Uncached memory cannot be executed
    // with the MPU on: MediaTek's table makes every code region cacheable.)
    unsafe extern "C" {
        fn _icache_on(bits: u32);
    }
    // SAFETY: the routine only sets MCTREN bits and runs cache operations.
    if ICACHE {
        unsafe { _icache_on(MCTREN_ICACHE | MCTREN_BTB | MCTREN_RAS) };
    }
    if TCM {
        csr_set!(csr::MCTREN, MCTREN_ITCM | MCTREN_DTCM);
    }
    if DCACHE {
        // Switch the D-cache on and at once drop what it holds (it may hold
        // lines of the last run, which a reset of the SCP leaves in place),
        // with no store in between. Nothing shared with the application
        // processor is in the cached region: the mailboxes are at 0xb3100 and
        // the rings in DRAM.
        // SAFETY: no stores between the two; nothing cached is dirty yet.
        unsafe {
            core::arch::asm!(
                "csrs 0x7c0, {bit}",
                "li t0, 0x18",
                ".word (5 << 15) | 0x400f",
                bit = in(reg) MCTREN_DCACHE,
                out("t0") _,
            )
        };
    }
    if UNKNOWN_BITS {
        csr_set!(csr::MCTREN, MCTREN_UNKNOWN);
    }
    // MCTREN_UNKNOWN is not set: with it, no message from the kernel arrived.
}

/// The memory map in the MPU; not yet switched on (see `init`).
fn init_mpu() {
    let mut enabled = 0u32;
    for (i, (start, end, attributes)) in ENTRIES.iter().enumerate() {
        let (low, high) = (start | attributes, *end);
        // The MPU's CSRs are numbered, so each needs its own instruction.
        macro_rules! entry {
            ($n:literal) => {{
                csr_write!(0x9e0 + $n, low);
                csr_write!(0x9f0 + $n, high);
            }};
        }
        match i {
            0 => entry!(0),
            1 => entry!(1),
            2 => entry!(2),
            3 => entry!(3),
            _ => entry!(4),
        }
        enabled |= 1 << i;
    }
    csr_write!(MPU_ENTRY_EN, enabled);
}
