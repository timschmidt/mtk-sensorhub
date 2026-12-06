//! Start-up: the loader the bootloader expects, then the run-time set-up.
//!
//! The bootloader (MediaTek's LK) copies the image's first 8 KB into SRAM at 0
//! and fills in the region table at 4: where in DRAM it put the image, and how
//! big it is. It refuses to boot the phone unless the table's size word reads
//! 0x38. The SCP then starts at 0 on both hardware threads. Thread 0 maps the
//! DRAM into the SCP's window at 0x2000_0000, copies the rest of the image into
//! SRAM, sets up the stack, the trap vector and the FPU, clears .bss and calls
//! `rust_start`. Thread 1 sleeps.

core::arch::global_asm!(
    r#"
    .section .loader.header, "ax"
    .globl _start
_start:
    .option push
    .option norvc
    j _loader
    .option pop

    /* struct scp_region_info_st, filled in by the bootloader. */
    .globl region_info
region_info:
    .word 0, 0, 0, 0, 0, 0, 0
    .word 0x38              /* struct_size */
    .word 0, 0, 0, 0, 0, 0

    .section .loader.text, "ax"
    /* Switch on the MCTREN bits in a0 and invalidate the I-cache (see
     * cache.rs). At a fixed, line-aligned place, and its bytes must never
     * change: until the invalidation, the cache may serve this line from an
     * earlier run. */
    .balign 64
    .globl _icache_on
_icache_on:
    .option push
    .option norvc
    csrs 0x7c0, a0
    li t0, 0x08
    .word (5 << 15) | 0x400f
    fence.i
    ret
    .option pop

_loader:
    /* First of all: caches off, then discarded. Neither a reset of the SCP nor
     * a reboot of the phone clears MCTREN, so the caches may still hold the last
     * run's lines, or the last firmware's code, and its other bits (clock
     * gating in wfi, the MPU) may be the last firmware's too. */
    csrr t0, 0x7c0          /* kept for the log (mscratch) */
    csrw mscratch, t0
    li t0, 0x183            /* caches, clock gating in wfi, MPU */
    csrc 0x7c0, t0
    li t0, 0x18             /* invalidate the D-cache */
    .word (5 << 15) | 0x400f
    li t0, 0x08             /* invalidate the I-cache */
    .word (5 << 15) | 0x400f
    fence.i
    /* MediaTek's loader sets bits 0 and 4 of its CSR 0xbd0 first thing; without
     * them the SCP never enters hardware sleep on `wfi`. */
    csrsi 0xbd0, 0x11
    csrw mie, zero
    csrr t0, mhartid
    bnez t0, _park

    /* The DRAM window: SCP 0x2xxxxxxx reaches the 256 MB that holds the image. */
    lw t0, 4(zero)          /* ap_loader_start */
    srli t0, t0, 28
    slli t0, t0, 16
    ori t0, t0, 0x600
    li t1, 0x700a5060
    sw t0, 0(t1)

    /* Copy the image after the loader from DRAM into SRAM. */
    lw t0, 12(zero)         /* ap_firmware_start: the image's byte 0x2000 */
    slli t0, t0, 4
    srli t0, t0, 4
    li t1, 0x20000000
    add t0, t0, t1
    lw t1, 8(zero)          /* ap_loader_size: where the copy starts */
    lw t2, 16(zero)         /* ap_firmware_size: where it ends */
1:
    bgeu t1, t2, 2f
    lw t3, 0(t0)
    sw t3, 0(t1)
    addi t0, t0, 4
    addi t1, t1, 4
    j 1b
2:
    fence
    fence.i

    .option push
    .option norelax
    la gp, __global_pointer$
    .option pop
    la sp, _stack_top
    /* Vectored, as MediaTek's loader sets it: waking from clock-gated sleep
     * enters at the interrupt's vector whatever the mode says. */
    la t0, _vectors
    ori t0, t0, 1
    csrw mtvec, t0
    li t0, 0x2000           /* mstatus.FS: the FPU on */
    csrs mstatus, t0
    /* MediaTek's loader sets mstatus bits 25 and 23 (0x170, 0x1a8), and its
     * tasks run with 26 and 24 as well (initial mstatus 0x05005880; read
     * 0x05014088 from the running firmware): unnamed, apparently feature
     * enables with their copies saved across traps, like MIE and MPIE. */
    li t0, 0x07800000         /* bits 23-26 */
    csrs mstatus, t0
    csrw fcsr, zero

    la t0, _sbss
    la t1, _ebss
3:
    bgeu t0, t1, 4f
    sw zero, 0(t0)
    addi t0, t0, 4
    j 3b
4:
    call rust_start

_park:
    /* Thread 1 waits here for good. It still needs a trap vector of its own,
     * as MediaTek's loader gives both threads: waking from clock-gated sleep
     * reaches both, and through the reset value of mtvec (base 0) it entered
     * at 0x10, inside the region table. */
    csrw mie, zero
    la t0, _park_vectors
    ori t0, t0, 1
    csrw mtvec, t0
5:
    wfi
    j 5b

    /* The vector table: every cause goes to the one handler. */
    .section .text.trap, "ax"
    /* 4 KB aligned: waking from clock-gated sleep takes the vector base as
     * mtvec with its low 12 bits cleared. MediaTek's table is at 0x1000. */
    .balign 4096
    .globl _vectors
_vectors:
    .option push
    .option norvc
    .rept 32
    j _trap_entry
    .endr
    .option pop

    /* Thread 1's vector table: back to its wait (MediaTek's unused vectors
     * are a bare mret too). */
    .balign 4096
_park_vectors:
    .option push
    .option norvc
    .rept 32
    mret
    .endr
    .option pop

    /* Traps: save what a call may clobber, let Rust handle it, return. */
    .balign 4
    .globl _trap_entry
_trap_entry:
    addi sp, sp, -160
    sw ra, 0(sp)
    sw t0, 4(sp)
    sw t1, 8(sp)
    sw t2, 12(sp)
    sw t3, 16(sp)
    sw t4, 20(sp)
    sw t5, 24(sp)
    sw t6, 28(sp)
    sw a0, 32(sp)
    sw a1, 36(sp)
    sw a2, 40(sp)
    sw a3, 44(sp)
    sw a4, 48(sp)
    sw a5, 52(sp)
    sw a6, 56(sp)
    sw a7, 60(sp)
    fsw ft0, 64(sp)
    fsw ft1, 68(sp)
    fsw ft2, 72(sp)
    fsw ft3, 76(sp)
    fsw ft4, 80(sp)
    fsw ft5, 84(sp)
    fsw ft6, 88(sp)
    fsw ft7, 92(sp)
    fsw ft8, 96(sp)
    fsw ft9, 100(sp)
    fsw ft10, 104(sp)
    fsw ft11, 108(sp)
    fsw fa0, 112(sp)
    fsw fa1, 116(sp)
    fsw fa2, 120(sp)
    fsw fa3, 124(sp)
    fsw fa4, 128(sp)
    fsw fa5, 132(sp)
    fsw fa6, 136(sp)
    fsw fa7, 140(sp)
    frcsr t0
    sw t0, 144(sp)

    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    lw a3, 0(sp)
    call trap_rust

    lw t0, 144(sp)
    fscsr t0
    flw ft0, 64(sp)
    flw ft1, 68(sp)
    flw ft2, 72(sp)
    flw ft3, 76(sp)
    flw ft4, 80(sp)
    flw ft5, 84(sp)
    flw ft6, 88(sp)
    flw ft7, 92(sp)
    flw ft8, 96(sp)
    flw ft9, 100(sp)
    flw ft10, 104(sp)
    flw ft11, 108(sp)
    flw fa0, 112(sp)
    flw fa1, 116(sp)
    flw fa2, 120(sp)
    flw fa3, 124(sp)
    flw fa4, 128(sp)
    flw fa5, 132(sp)
    flw fa6, 136(sp)
    flw fa7, 140(sp)
    lw ra, 0(sp)
    lw t0, 4(sp)
    lw t1, 8(sp)
    lw t2, 12(sp)
    lw t3, 16(sp)
    lw t4, 20(sp)
    lw t5, 24(sp)
    lw t6, 28(sp)
    lw a0, 32(sp)
    lw a1, 36(sp)
    lw a2, 40(sp)
    lw a3, 44(sp)
    lw a4, 48(sp)
    lw a5, 52(sp)
    lw a6, 56(sp)
    lw a7, 60(sp)
    addi sp, sp, 160
    mret
"#
);

/// The region table the bootloader filled in.
#[repr(C)]
pub struct RegionInfo {
    pub ap_loader_start: u32,
    pub ap_loader_size: u32,
    pub ap_firmware_start: u32,
    pub ap_firmware_size: u32,
    pub ap_dram_start: u32,
    pub ap_dram_size: u32,
    pub ap_dram_backup_start: u32,
    pub struct_size: u32,
    pub scp_log_thru_ap_uart: u32,
    pub task_context_ptr: u32,
    pub scpctl: u32,
    pub regdump_start: u32,
    pub regdump_size: u32,
    pub ap_params_start: u32,
}

const _: () = assert!(core::mem::size_of::<RegionInfo>() == 0x38);

pub fn region_info() -> &'static RegionInfo {
    unsafe extern "C" {
        static region_info: RegionInfo;
    }
    // SAFETY: the bootloader wrote it before the SCP started, and nothing writes
    // it afterwards.
    unsafe { &*core::ptr::addr_of!(region_info) }
}
