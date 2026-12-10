/* ============================================================================
 * STM32G431 (128KB Flash, 32KB RAM) App 链接脚本 — 适配 low_finger_bend / wave
 * 与 Bootloader / ota_shared.h 严格一致的分区隔离：
 *   0x08000000 ~ 0x08003FFF ( 16KB, Page  0~7 ): Finger Bootloader
 *   0x08004000 ~ 0x0801E7FF (106KB, Page  8~60): App 代码区（升级/烧录仅擦写此区）
 *   0x0801E800 ~ 0x0801EFFF (  2KB, Page 61   ): OTA Meta 页
 *   0x0801F000 ~ 0x0801F7FF (  2KB, Page 62   ): 节点配置页（绝不覆盖）
 *   0x0801F800 ~ 0x0801FFFF (  2KB, Page 63   ): 霍尔/磁编零点页（绝不覆盖）
 *   0x20007FF0 ~ 0x20007FFF ( 16B             ): OTA_SRAM_FLAG_ADDR（保留区）
 * ============================================================================ */
ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size  = 0x200;
_Min_Stack_Size = 0x400;

MEMORY
{
  RAM         (xrw) : ORIGIN = 0x20000000, LENGTH = 0x7FF0
  BOOT_FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 16K
  APP_FLASH   (rx)  : ORIGIN = 0x08004000, LENGTH = 0x1A800
  OTA_META    (r)   : ORIGIN = 0x0801E800, LENGTH = 2K
  PARAM_FLASH (r)   : ORIGIN = 0x0801F000, LENGTH = 4K
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >APP_FLASH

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
  } >APP_FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >APP_FLASH

  .ARM.extab :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >APP_FLASH

  .ARM :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >APP_FLASH

  .preinit_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
    . = ALIGN(4);
  } >APP_FLASH

  .init_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
    . = ALIGN(4);
  } >APP_FLASH

  .fini_array :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(4);
  } >APP_FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    *(.RamFunc)
    *(.RamFunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> APP_FLASH

  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /DISCARD/ :
  {
    libc.a(*)
    libm.a(*)
    libgcc.a(*)
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
