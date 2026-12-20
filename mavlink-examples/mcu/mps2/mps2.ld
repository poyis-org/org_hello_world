/* mps2.ld: memory map, sized like a small MCU (256 KiB flash, 64 KiB RAM)
 * so the size report means something. QEMU's MPS2 has more. */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 256K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 64K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Stack = 4K;

SECTIONS
{
    .text : {
        KEEP(*(.isr_vector))
        *(.text*) *(.rodata*)
        . = ALIGN(4);
    } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    _sidata = LOADADDR(.data);
    .data : {
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    .bss (NOLOAD) : {
        _sbss = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM
    end = .;                     /* heap start for newlib's sbrk (snprintf may use it) */
    ASSERT(_ebss + _Min_Stack <= _estack, "not enough RAM left for the stack")
}
