/*
 * Bootloader linker script, STM32G474RE. Same RAM layout as the application
 * so the .noinit boot request word sits at the same address.
 *
 *   0x0800 0000  28 KB   bootloader               <- this image
 *   0x0800 7000  4 KB    boot-control records
 *   0x0800 8000  224 KB  application (slot A)
 *   0x0804 0000  224 KB  update slot (slot B)
 *   0x0807 8000  32 KB   config / calibration
 *   0x1000 0000  32 KB   CCM SRAM: control-loop code and data
 *   0x2000 0000  96 KB   SRAM1 + SRAM2
 */
ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size = 0x200;
_Min_Stack_Size = 0x800;

MEMORY
{
  FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 28K   /* + 4 KB boot-control records */
  CCMRAM (xrw) : ORIGIN = 0x10000000, LENGTH = 32K
  RAM    (xrw) : ORIGIN = 0x20000000, LENGTH = 96K - 32
  NOINIT (rw)  : ORIGIN = 0x20017FE0, LENGTH = 32
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(512);
    KEEP(*(.isr_vector))
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM : {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  .preinit_array : {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } >FLASH
  .init_array : {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } >FLASH
  .fini_array : {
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
    *(.data)
    *(.data*)
    *(.ramfunc)
    *(.ramfunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  /* End of the image: tools/sign_image.py pads to 8 bytes. */
  _image_end = LOADADDR(.data) + SIZEOF(.data);

  .bss :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  .noinit (NOLOAD) :
  {
    KEEP(*(.noinit))
  } >NOINIT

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
