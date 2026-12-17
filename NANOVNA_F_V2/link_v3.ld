/* NanoVNA-F V3 (Artery AT32F403A; the start screen shows the flash size, the stock image needs 224 KB RAM).
 * Nothing above the first 512 KB is used:
 *   0x08000000  64 KB   the U-disk bootloader (never touched)
 *   0x08010000  176 KB  the application (this image). V0.4 must stay inside 176 KB: it is the release
 *                       that copies the old settings area (below) to the new one before anything
 *                       bigger can overwrite it. From V0.5 the application may use up to 400 KB.
 *   0x0803C000  48 KB   V0.1-V0.3 settings, calibrations, S21 thru calibrations (FLASH2_OLD_BASE)
 *   0x08074000  48 KB   from V0.4: the same, moved (FLASH2_BASE in hw.h, see v3_store.h)
 * The stock firmware's image covers 0x08010000-0x0804A000, so going back to stock replaces the old
 * area but not the new one.
 * RAM: variables and .bss in the first 96 KB; .bss_hi (big buffers) from 96 KB up to 24 KB below the
 * top of 224 KB, where startup.c puts the stack.
 */
MEMORY {
  FLASH (rx)  : ORIGIN = 0x08010000, LENGTH = 400K  /* V0.5: up to the settings area at 0x08074000 */
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 96K
  RAM_HI (rw) : ORIGIN = 0x20018000, LENGTH = 104K   /* 224 KB parts only; 24 KB stack above it */
}
_estack = ORIGIN(RAM) + LENGTH(RAM);   /* the stack's top on a 96 KB part; with EOPB0 = 0xFE startup.c
                                          puts it at 0x20038000 instead, the top of 224 KB */
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  /* .bss_hi first: the .bss* pattern below would otherwise take it */
  .bss_hi (NOLOAD) : { _sbss_hi = .; *(.bss_hi*) . = ALIGN(4); _ebss_hi = .; } > RAM_HI
  .bss  : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  _image_end = LOADADDR(.data) + SIZEOF(.data);   /* first flash address past this image */
}
ASSERT(_image_end <= 0x08074000, "the app runs into the settings area (FLASH2_BASE in hw.h)")
