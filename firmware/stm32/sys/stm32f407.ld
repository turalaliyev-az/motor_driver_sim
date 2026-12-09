/*
 * STM32F407VG (1 MB flash, 128 KB SRAM + 64 KB CCM) — node firmware-i üçün linker skripti.
 *
 *   0x08000000  sektor 0  (16 KB)   vektor cədvəli (yalnız)
 *   0x08004000  sektor 1  (16 KB)   parametrlər A  — param_store
 *   0x08008000  sektor 2  (16 KB)   parametrlər B
 *   0x0800C000  sektor 3+ (976 KB)  kod və sabitlər
 *
 * Parametr sektorları kiçik (16 KB) olanlardır: silmə ~0.25 s çəkir, 128 KB sektor isə ~1-2 s.
 * Stek CCM-dədir (0 gözləmə, DMA çatmır); .data/.bss/.ramfunc SRAM-dadır (CCM-dən kod icra olunmur).
 */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH_VEC (rx)  : ORIGIN = 0x08000000, LENGTH = 16K
    FLASH_PAR (r)   : ORIGIN = 0x08004000, LENGTH = 32K
    FLASH     (rx)  : ORIGIN = 0x0800C000, LENGTH = 976K
    RAM       (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    CCMRAM    (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
}

_stack_size = 8K;
_estack     = ORIGIN(CCMRAM) + LENGTH(CCMRAM);
_sstack     = _estack - _stack_size;

__param_a = ORIGIN(FLASH_PAR);
__param_b = ORIGIN(FLASH_PAR) + 16K;

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH_VEC

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.glue_7) *(.glue_7t) *(.eh_frame)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH

    .preinit_array : { KEEP(*(.preinit_array*)) } > FLASH
    .init_array    : { KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) } > FLASH
    .fini_array    : { KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) } > FLASH

    _sidata = LOADADDR(.data);

    /* .ramfunc: flash silinərkən/yazılarkən icra olunan kod (flash həmin an oxunmur) */
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.ramfunc)
        *(.ramfunc*)
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /* reset-dən sağ çıxır (yalnız qida kəsiləndə itir): qəza məlumatı */
    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        *(.noinit)
        *(.noinit*)
        . = ALIGN(4);
    } > RAM

    .stack (NOLOAD) :
    {
        . = ALIGN(8);
        . = . + _stack_size;
    } > CCMRAM

}
