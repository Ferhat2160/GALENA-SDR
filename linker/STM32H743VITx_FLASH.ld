/* STM32H743VITx linker script — Malahit open firmware.
 * Memory map per the RE/analysis doc §8. DMA buffers go in D2-SRAM (reachable by
 * DMA1/2); large decoder scratch in AXI-SRAM. Configure the MPU to mark the D2
 * DMA region non-cacheable (or do cache maintenance). UNTESTED scaffold. */

ENTRY(Reset_Handler)

_estack = ORIGIN(DTCM) + LENGTH(DTCM);   /* top of DTCM = initial SP (0x20020000) */
_Min_Heap_Size  = 0;      /* malloc heap lives in AXI-SRAM (see _heap_start) */
_Min_Stack_Size = 0x4000;

MEMORY
{
  FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 2048K
  DTCM   (xrw) : ORIGIN = 0x20000000, LENGTH = 128K   /* .data/.bss + stack  */
  ITCM   (xrw) : ORIGIN = 0x00000000, LENGTH = 64K
  AXISRAM(xrw) : ORIGIN = 0x24000000, LENGTH = 512K   /* decoder scratch     */
  D2SRAM (xrw) : ORIGIN = 0x30000000, LENGTH = 288K   /* DMA sample buffers  */
  D3SRAM (xrw) : ORIGIN = 0x38000000, LENGTH = 64K
}

SECTIONS
{
  .isr_vector : { . = ALIGN(4); KEEP(*(.isr_vector)) . = ALIGN(4); } >FLASH

  .text : {
    . = ALIGN(4); *(.text) *(.text*) *(.glue_7) *(.glue_7t) *(.eh_frame)
    KEEP(*(.init)) KEEP(*(.fini)) . = ALIGN(4); _etext = .;
  } >FLASH

  .rodata : { . = ALIGN(4); *(.rodata) *(.rodata*) . = ALIGN(4); } >FLASH
  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } >FLASH
  .ARM : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } >FLASH

  .preinit_array : { PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .); } >FLASH
  .init_array    : { PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) PROVIDE_HIDDEN(__init_array_end = .); } >FLASH
  .fini_array    : { PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .); } >FLASH

  _sidata = LOADADDR(.data);
  .data : {
    . = ALIGN(4); _sdata = .; *(.data) *(.data*) . = ALIGN(4); _edata = .;
  } >DTCM AT>FLASH

  .bss : {
    . = ALIGN(4); _sbss = .; __bss_start__ = _sbss;
    *(.bss) *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; __bss_end__ = _ebss;
  } >DTCM

  ._user_heap_stack : {
    . = ALIGN(8); PROVIDE(end = .); PROVIDE(_end = .);
    . = . + _Min_Heap_Size; . = . + _Min_Stack_Size; . = ALIGN(8);
  } >DTCM

  /* CPU-only working buffers in ITCM (code runs from flash, so this RAM was unused). No DMA but
   * MDMA reaches ITCM: nothing a DMA reads or writes goes here. The first 64 bytes stay empty so
   * no object sits at address 0 (a NULL pointer). NOLOAD: main() zeroes _sitcm.._eitcm first. */
  .itcm_bss (NOLOAD) : { . = . + 64; . = ALIGN(8); _sitcm = .; *(.itcm_bss) *(.itcm_bss*) . = ALIGN(8); _eitcm = .; } >ITCM

  /* decoder working buffers (ft8_lib waterfall, rings) */
  .axisram (NOLOAD) : { . = ALIGN(4); *(.axisram) *(.axisram*) . = ALIGN(8); _heap_start = .; } >AXISRAM
  _heap_end = ORIGIN(AXISRAM) + LENGTH(AXISRAM);

  /* DMA-reachable sample buffers (SAI IQ-in / audio-out) — keep MPU non-cacheable */
  .d2_dma (NOLOAD) : { . = ALIGN(32); *(.d2_dma) *(.d2_dma*) . = ALIGN(32); } >D2SRAM
  /* the MPU's non-cacheable region (hal/board.c) is the first 256K of D2 */
  ASSERT(ADDR(.d2_dma) + SIZEOF(.d2_dma) <= ORIGIN(D2SRAM) + 256K, "DMA buffers past the non-cacheable MPU region")
  /* bulk working buffers (FFT etc.): CPU only; past 256K they are cached */
  .d2_ram (NOLOAD) : { . = ALIGN(8); *(.d2_ram) *(.d2_ram*) . = ALIGN(8); } >D2SRAM

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
