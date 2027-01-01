OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
  CODE (rx)  : ORIGIN = 0x00000000, LENGTH = 128K
  DATA (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

SECTIONS
{
  .text : ALIGN(4)
  {
    KEEP(*(.text.init))
    *(.text .text.*)
    . = ALIGN(4);
  } > CODE

  .rodata : ALIGN(4)
  {
    *(.rodata .rodata.*)
    *(.srodata .srodata.*)
    . = ALIGN(4);
  } > CODE

  .data : ALIGN(4)
  {
    _data_start = .;
    *(.data .data.*)
    *(.sdata .sdata.*)
    . = ALIGN(4);
    _data_end = .;
  } > DATA AT > CODE

  _data_lma = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {
    _bss_start = .;
    *(.bss .bss.*)
    *(.sbss .sbss.*)
    *(COMMON)
    . = ALIGN(4);
    _bss_end = .;
  } > DATA

  _stack_top = 0x20007FE0;
}
