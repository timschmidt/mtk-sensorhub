/* The SCP's SRAM (L2TCM): 768 KB from address 0, as the SCP sees it.
 *
 * The bootloader copies the first 8 KB of the image (the loader) into SRAM and
 * fills in the region table at 4; the loader copies the rest from DRAM. So the
 * loader's code must lie in the first 8 KB, and everything else in the image is
 * copied as it is: .data needs no copy of its own. */
MEMORY
{
    /* Code, data and the stack. */
    SRAM (rwx) : ORIGIN = 0, LENGTH = 0xb3000
    /* The mailboxes' memory: the one part of SRAM the secure firmware lets the
     * application processor write, where MediaTek's firmware has it. */
    MBOX (rw) : ORIGIN = 0xb3100, LENGTH = 0x500
}

ENTRY(_start)

SECTIONS
{
    .loader 0 :
    {
        KEEP(*(.loader.header))
        KEEP(*(.loader.text))
        _loader_end = .;
    } > SRAM

    .text :
    {
        *(.text.trap)
        *(.text .text.*)
    } > SRAM

    .rodata : ALIGN(4)
    {
        *(.srodata .srodata.*)
        *(.rodata .rodata.*)
    } > SRAM

    .data : ALIGN(4)
    {
        __global_pointer$ = . + 0x800;
        *(.sdata .sdata.*)
        *(.data .data.*)
        . = ALIGN(4);
        _image_end = .;
    } > SRAM

    /* The mailboxes' shared memory: the application processor reads and writes it. */
    .mbox (NOLOAD) :
    {
        *(.mbox)
    } > MBOX

    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.sbss .sbss.*)
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > SRAM

    _stack_top = ORIGIN(SRAM) + LENGTH(SRAM);
    _stack_size = _stack_top - _ebss;

    /DISCARD/ : { *(.eh_frame) *(.eh_frame_hdr) }
}

ASSERT(_loader_end <= 0x2000, "the loader must fit in the 8 KB the bootloader copies")
ASSERT(_stack_size >= 0x4000, "less than 16 KB left for the stack")
