ENTRY(sim_reset)
MEMORY {
 FLASH (rx) : ORIGIN = 0, LENGTH = 256K
 SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
SECTIONS {
 .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
 .ARM.exidx : { *(.ARM.exidx*) } > FLASH
 .data : { *(.data*) . = ALIGN(4); } > SRAM AT> FLASH
 .bss (NOLOAD) : { *(.bss*) *(COMMON) . = ALIGN(4); } > SRAM
 end = .;
}
ASSERT(end + 8192 < 0x20008000, "Insufficient emulator stack/scratch")
