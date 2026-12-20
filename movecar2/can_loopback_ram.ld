ENTRY(Reset_Handler)

MEMORY {
    SRAM (rwx) : ORIGIN = 0x24000000, LENGTH = 512K
}

SECTIONS {
    .vectors : { KEEP(*(.vectors)) } > SRAM
    .result 0x24000100 (NOLOAD) : { KEEP(*(.result)) } > SRAM
    .text : { *(.text*) *(.rodata*) } > SRAM
    .data : { *(.data*) } > SRAM
    .bss (NOLOAD) : {
        bss_start = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        bss_end = .;
    } > SRAM
    .trace 0x24004000 (NOLOAD) : { KEEP(*(.trace)) } > SRAM
}
