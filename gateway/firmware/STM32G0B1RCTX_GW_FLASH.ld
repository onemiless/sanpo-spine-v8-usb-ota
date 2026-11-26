/* SANPO SPINE V8 gateway linker script (MCU1 and MCU2), STM32G0B1RCTx.
 *
 *   0x08000000 .. 0x08019FFF  104 KiB  application (hard ceiling 0x0801A000)
 *   0x0801A000 .. 0x0801AFFF    4 KiB  R6 fault / bus-off snapshot slot A (0x0801A000) / slot B (0x0801A800)
 *   0x0801B000 .. 0x0801BFFF    4 KiB  Config v4 slot A (0x0801B000) / slot B (0x0801B800)
 *   0x0801C000 .. 0x0803FFFF  144 KiB  FACTORY PROTECTED: never erased or written
 */
ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size = 0x0;
_Min_Stack_Size = 0x1000;

MEMORY
{
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 144K
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 104K
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text) *(.text*) *(.glue_7) *(.glue_7t) *(.eh_frame)
    KEEP (*(.init))
    KEEP (*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata) *(.rodata*)
    KEEP(*(.gw_markers)) /* role + OTA markers checked by verify_gw_elf.py */
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM (READONLY) :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array (READONLY) :
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } >FLASH
  .init_array (READONLY) :
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } >FLASH
  .fini_array (READONLY) :
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data) *(.data*) *(.RamFunc) *(.RamFunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  /* Survives soft reset: Route A OTA request magic, read before .data/.bss init. */
  . = ALIGN(4);
  .noinit.ota (NOLOAD) : { *(.noinit.ota) } >RAM

  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss) *(.bss*) *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}

ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x0801A000, "Application exceeds the 104 KiB ceiling 0x0801A000")
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == 0x0801A000, "FLASH region must end at 0x0801A000")
