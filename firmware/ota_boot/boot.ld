/* Bootloader in the first 64 KiB, slot A's initial image placed after it. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 64K
  SLOTA (r)   : ORIGIN = 0x08010000, LENGTH = 64K
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS
{
  .slot_a : { KEEP(*(.slot_a)) } > SLOTA
}
INCLUDE sections.ld
