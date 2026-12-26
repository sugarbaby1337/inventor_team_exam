ENTRY(Reset_Handler)
MEMORY {
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
  RAM (xrw) : ORIGIN = 0x20000000, LENGTH = 20K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : {
    *(.text*) *(.rodata*) *(.glue_7*) KEEP(*(.init)) KEEP(*(.fini))
    . = ALIGN(4);
  } > FLASH
  .ARM.extab : { *(.ARM.extab*) } > FLASH
  .ARM.exidx : {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH
  .preinit_array (READONLY) : {
    __preinit_array_start = .;
    KEEP(*(.preinit_array*))
    __preinit_array_end = .;
  } > FLASH
  .init_array (READONLY) : {
    __init_array_start = .;
    KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array))
    __init_array_end = .;
  } > FLASH
  .fini_array (READONLY) : {
    __fini_array_start = .;
    KEEP(*(.fini_array*))
    __fini_array_end = .;
  } > FLASH
  .data : {
    . = ALIGN(4); _sdata = .;
    *(.data*) *(.RamFunc*)
    . = ALIGN(4); _edata = .;
  } > RAM AT> FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : {
    . = ALIGN(4); _sbss = .; __bss_start__ = .;
    *(.bss*) *(COMMON)
    . = ALIGN(8); _ebss = .; __bss_end__ = .;
    end = .; _end = .;
  } > RAM
  ASSERT(_ebss + 4096 <= _estack, "Reserve at least 4 KiB for stack")
}
