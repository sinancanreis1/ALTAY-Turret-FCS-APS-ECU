/* Linker script for ALTAY Turret Mission ECU targeting ARM Cortex-M4F (STM32F407VG class) */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

_estack = ORIGIN(SRAM) + LENGTH(SRAM);
_min_stack_size = 0x2000; /* 8 KB deterministic stack guard */

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM AT> FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > SRAM

    ._stack_guard (NOLOAD) :
    {
        . = ALIGN(32);
        _sstack_guard = .;
        . = . + 32; /* 32-byte ARM MPU No-Access Hardware Stack Overflow Guard */
        _estack_guard = .;
        . = . + _min_stack_size;
        . = ALIGN(8);
    } > SRAM
}
