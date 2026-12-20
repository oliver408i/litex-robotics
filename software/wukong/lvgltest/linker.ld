INCLUDE generated/output_format.ld
ENTRY(_start)
__DYNAMIC = 0;
INCLUDE generated/regions.ld
/* Everything in DDR3 from main_ram base; stack ALSO in DDR3 (LVGL needs more than the
   8 KB SRAM), topping out 64 KB below the video framebuffer at 0x40c00000. */
SECTIONS
{
	.text : { _ftext = .; *crt0*(.text) KEEP(*crt0*(.text)) KEEP(*(.text.isr)) *(.text .stub .text.* .gnu.linkonce.t.*) _etext = .; } > main_ram
	.rodata : { . = ALIGN(8); _frodata = .; *(.rodata .rodata.* .gnu.linkonce.r.*) *(.rodata1) *(.got .got.*) *(.toc .toc.*) . = ALIGN(8); _erodata = .; } > main_ram
	.data : { . = ALIGN(8); _fdata = .; *(.data .data.* .gnu.linkonce.d.*) *(.data1) _gp = ALIGN(16); *(.sdata .sdata.* .gnu.linkonce.s.*) . = ALIGN(8); _edata = .; } > main_ram
	.bss : { . = ALIGN(8); _fbss = .; *(.dynsbss) *(.sbss .sbss.* .gnu.linkonce.sb.*) *(.scommon) *(.dynbss) *(.bss .bss.* .gnu.linkonce.b.*) *(COMMON) . = ALIGN(8); _ebss = .; _end = .; } > main_ram
	/DISCARD/ : { *(.eh_frame) *(.comment) }
}
PROVIDE(_fstack = 0x40bf0000);
ASSERT(_end < 0x40b00000, "image + bss runs into the stack / framebuffer area");
/* Runs from RAM: .data is already in place, so crt0 data_init must copy onto
   itself. LOADADDR(.data) is NOT _fdata (the ALIGN(8) inside .data can put
   _fdata 4 bytes later), and crt0 then smears one word over all of .data. */
PROVIDE(_fdata_rom = _fdata);
PROVIDE(_edata_rom = _edata);
