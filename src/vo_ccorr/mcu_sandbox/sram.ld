/* Стендовый образ находится в начале выделенных 8 КиБ. */
ENTRY(_start)
SECTIONS {
    . = 0xff6fe000;
    .text : { *(.text.start) *(.text*) *(.rodata*) }
    .data : { *(.sdata*) *(.data*) }
    .bss : { *(.sbss*) *(.bss*) }
    ASSERT(. <= 0xff6fe800, "code overlaps job")
}
