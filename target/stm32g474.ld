/* ============================================================================
 * STM32G474 (512KB Flash, 128KB RAM) App 链接脚本 — 适配 low_master
 * 与 Bootloader / ota_shared.h 严格一致的分区隔离：
 *   0x08000000 ~ 0x08007FFF ( 32KB): Master Bootloader
 *   0x08008000 ~ 0x0803FFFF (224KB): Bank 1 App 代码区（升级/烧录仅擦写此区）
 *   0x08040000 ~ 0x08077FFF (224KB): Bank 2 OTA Download / Backup 区
 *   0x08078000 ~ 0x08079FFF (  8KB): 双页交替 OTA Meta A/B 区
 *   0x0807F800 ~ 0x0807FFFF (  2KB): Page 255 系统配置页（绝不覆盖）
 *   0x2001FFF0 ~ 0x2001FFFF ( 16B ): OTA_SRAM_FLAG_ADDR（保留区）
 * ============================================================================ */
ENTRY(Reset_Handler)

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size  = 0x400;
_Min_Stack_Size = 0x800;

MEMORY
{
  RAM         (xrw) : ORIGIN = 0x20000000, LENGTH = 0x1FFF0
  BOOT_FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
  APP_FLASH   (rx)  : ORIGIN = 0x08008000, LENGTH = 0x38000
  DL_FLASH    (r)   : ORIGIN = 0x08040000, LENGTH = 0x38000
  PARAM_FLASH (r)   : ORIGIN = 0x08078000, LENGTH = 32K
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
