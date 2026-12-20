// Bare-metal framebuffer test for vexii_fb600 (VexiiRiscv standard + Zicbom,
// no coherent DMA, LiteX VideoFrameBuffer in DDR3). Driven from the host over
// Etherbone through ctrl_scratch (a CSR, so the CPU reads it uncached):
//   host writes a command word, firmware runs it, then writes 0xD0000000|cmd.
// Results go to a mailbox in DDR3 (MBOX), pushed out of the D$ with cbo.clean,
// so the host can read them over Etherbone -- which also exercises the flush.
//
//   1  draw pattern A over the whole frame, NO cache clean (expect a few KB stale)
//   2  cbo.clean the whole framebuffer
//   3  draw pattern A + clean, timed      -> mbox[1] = fill ticks, mbox[2] = clean ticks
//   4  bouncing-box animation, mbox[3] frames, cleaning only the touched lines
//      -> mbox[4] = ticks for those frames (sys clock), runs until scratch changes
//
// Pattern A(x, y) = (x*255/(W-1)) << 16 | (y*255/(H-1)) << 8 | ((x ^ y) & 0xff)
#include <stdint.h>
#include <stdio.h>
#include <generated/csr.h>
#include <generated/soc.h>

#define W    VIDEO_FRAMEBUFFER_HRES
#define H    VIDEO_FRAMEBUFFER_VRES
#define FB   ((volatile uint32_t *)VIDEO_FRAMEBUFFER_BASE)
#define MBOX ((volatile uint32_t *)(VIDEO_FRAMEBUFFER_BASE - 0x1000))
#define LINE 64  /* L1 D$ line size */

static inline void cbo_clean(const volatile void *p)
{
	/* cbo.clean 0(rs1): MISC-MEM opcode, funct3=2, imm=1 */
	asm volatile(".insn i 0x0F, 2, x0, %0, 1" :: "r"(p) : "memory");
}

static void clean_range(const volatile void *start, uint32_t bytes)
{
	uintptr_t a = (uintptr_t)start & ~(uintptr_t)(LINE - 1);
	uintptr_t e = (uintptr_t)start + bytes;
	for (; a < e; a += LINE)
		cbo_clean((const volatile void *)a);
	asm volatile("fence" ::: "memory");
}

static uint32_t ticks(void)
{
	timer0_update_value_write(1);
	return 0xffffffffu - timer0_value_read();   /* counts up */
}

static uint32_t pat_a(int x, int y)
{
	return (uint32_t)(x * 255 / (W - 1)) << 16 | (uint32_t)(y * 255 / (H - 1)) << 8 |
	       (uint32_t)((x ^ y) & 0xff);
}

static void draw_a(void)
{
	volatile uint32_t *p = FB;
	for (int y = 0; y < H; y++)
		for (int x = 0; x < W; x++)
			*p++ = pat_a(x, y);
}

static void mbox_set(int i, uint32_t v)
{
	MBOX[i] = v;
	clean_range(&MBOX[i], 4);
}

static void fill_rect(int x0, int y0, int w, int h, uint32_t c)
{
	for (int y = y0; y < y0 + h; y++) {
		volatile uint32_t *p = &FB[y * W + x0];
		for (int x = 0; x < w; x++)
			p[x] = c;
		clean_range(p, w * 4);
	}
}

static void animate(void)
{
	const int B = 96;
	int x = 10, y = 10, dx = 3, dy = 2;
	uint32_t frames = 0, t0;
	/* background */
	for (int i = 0; i < W * H; i++)
		FB[i] = 0x00202040;
	clean_range(FB, W * H * 4);
	t0 = ticks();
	while (ctrl_scratch_read() == 4) {
		fill_rect(x, y, B, B, 0x00202040);              /* erase */
		x += dx; y += dy;
		if (x <= 1 || x + B >= W - 1) dx = -dx;
		if (y <= 1 || y + B >= H - 1) dy = -dy;
		fill_rect(x, y, B, B, 0x00ffa000 ^ (frames << 2 & 0xff));
		frames++;
		if ((frames & 63) == 0) {
			mbox_set(3, frames);
			mbox_set(4, ticks() - t0);
		}
	}
	mbox_set(3, frames);
	mbox_set(4, ticks() - t0);
}

int main(void)
{
	timer0_en_write(0);
	timer0_reload_write(0xffffffffu);
	timer0_load_write(0xffffffffu);
	timer0_en_write(1);

	printf("fbtest: %dx%d fb @0x%08x, mbox @0x%08x\n", W, H,
	       (unsigned)VIDEO_FRAMEBUFFER_BASE, (unsigned)(uintptr_t)MBOX);
	mbox_set(0, 0x46425432);   /* "FBT2" */
	ctrl_scratch_write(0xF0000000);
	for (;;) {
		uint32_t cmd = ctrl_scratch_read();
		uint32_t t;
		switch (cmd) {
		case 1: draw_a(); break;
		case 2: clean_range(FB, W * H * 4); break;
		case 3:
			t = ticks(); draw_a(); mbox_set(1, ticks() - t);
			t = ticks(); clean_range(FB, W * H * 4); mbox_set(2, ticks() - t);
			break;
		case 4: animate(); continue;   /* exits when the host changes scratch */
		default: continue;
		}
		printf("fbtest: cmd %u done\n", (unsigned)cmd);
		ctrl_scratch_write(0xD0000000 | cmd);
	}
	return 0;
}
