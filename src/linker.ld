/* linker.ld - tells the linker where code and data live on the STM32F407. */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K   /* program memory   */
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K    /* main data memory */
}

_estack = ORIGIN(RAM) + LENGTH(RAM);                    /* stack starts at the top of RAM and grows down */

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH      /* must be first: the CPU reads it at reset */

    .text : {                                           /* code and read-only data */
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    _sidata = LOADADDR(.data);                          /* where .data's initial values sit in flash */

    .data : {                                           /* initialised globals: live in RAM, stored in flash */
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss : {                                            /* zero-initialised globals */
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    ASSERT(_ebss + 4K <= _estack, "RAM is full: less than 4 KB left for the stack")
}
