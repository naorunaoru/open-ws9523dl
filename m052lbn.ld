/* Linker script for Nuvoton M052LBN (WS9523DL wireless subwoofer module)
 * - 8 KB APROM:  0x00000000 .. 0x00001FFF
 * - 4 KB SRAM:   0x20000000 .. 0x20000FFF
 */

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 8K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 4K
}

ENTRY(Reset_Handler)

__min_stack_size = 0x280; /* 640 bytes minimum reserved stack */

SECTIONS
{
  .text :
  {
    . = ALIGN(4);
    KEEP(*(.vectors))
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  .ARM.exidx :
  {
    *(.ARM.exidx*)
  } > FLASH

  __etext = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    __data_start__ = .;
    *(.data*)
    . = ALIGN(4);
    __data_end__ = .;
  } > RAM AT > FLASH

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    __bss_start__ = .;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    __bss_end__ = .;
  } > RAM

  __StackTop = ORIGIN(RAM) + LENGTH(RAM);
  __StackLimit = __StackTop - __min_stack_size;
  PROVIDE(__stack = __StackTop);

  ASSERT((__etext + (__data_end__ - __data_start__)) <= (ORIGIN(FLASH) + LENGTH(FLASH)),
         "APROM 8 KB limit exceeded")
  ASSERT(__bss_end__ <= __StackLimit,
         "SRAM 4 KB limit exceeded (insufficient stack headroom)")
}
