// LVGL on the Wukong's DDR3 framebuffer (vexii_fb600: VexiiRiscv standard + Zicbom,
// LiteX VideoFrameBuffer 1024x600 XRGB8888 at VIDEO_FRAMEBUFFER_BASE).
//
// DIRECT render mode: LVGL draws straight into the framebuffer (which is cached
// main_ram), and the flush callback only has to push the dirty area out of the
// write-back L1 D$ with cbo.clean so the scanout DMA sees it. No vsync yet, so
// fast animations can tear.
//
// Built three times by the Makefile (-DDEMO_BENCHMARK / _MUSIC / _WIDGETS).
// No input device yet (the panel's touch is USB-only for now).
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <generated/csr.h>
#include <generated/soc.h>

#include "lvgl.h"
#include "demos/lv_demos.h"

#define W  VIDEO_FRAMEBUFFER_HRES
#define H  VIDEO_FRAMEBUFFER_VRES
#define FB ((uint32_t *)VIDEO_FRAMEBUFFER_BASE)
#define LINE 64  /* L1 D$ line size */

static inline void cbo_clean(const void *p)
{
	asm volatile(".insn i 0x0F, 2, x0, %0, 1" :: "r"(p) : "memory");
}

static void clean_range(const void *start, uint32_t bytes)
{
	uintptr_t a = (uintptr_t)start & ~(uintptr_t)(LINE - 1);
	uintptr_t e = (uintptr_t)start + bytes;
	for (; a < e; a += LINE)
		cbo_clean((const void *)a);
	asm volatile("fence" ::: "memory");
}

/* ---- tick: timer0 free-running down-counter at sys clock -> ms ---------- */
static uint32_t last_cnt, frac, ms;

static uint32_t tick_ms(void)
{
	const uint32_t per_ms = CONFIG_CLOCK_FREQUENCY / 1000;
	timer0_update_value_write(1);
	uint32_t cnt = 0xffffffffu - timer0_value_read();   /* counts up, wraps */
	frac += cnt - last_cnt;
	last_cnt = cnt;
	ms += frac / per_ms;
	frac %= per_ms;
	return ms;
}

/* LVGL's TLSF allocator uses __builtin_ffs; with no Zbb, gcc emits a call to
 * __ffssi2, which LiteX's compiler-rt does not provide. */
int __ffssi2(int x);
int __ffssi2(int x)
{
	if (!x)
		return 0;
	int n = 1;
	while (!(x & 1)) { x = (int)((unsigned)x >> 1); n++; }
	return n;
}

/* Perf monitor's "CPU %" hook (LV_SYSMON_GET_IDLE in lv_conf.h). Bare metal:
 * no idle tracking, report 0 (100% busy); FPS is still real. */
uint32_t bm_get_idle_percent(void);
uint32_t bm_get_idle_percent(void) { return 0; }

/* ---- log: RAM ring buffer read over Etherbone (tools/lv_log.py) ---------- */
/* Console printf is far too slow (and blocks rendering); LVGL logs go here.
 * Layout at LOG_BASE: [0] magic "LOG1", [1] total bytes written, [2..] text ring. */
#define LOG_BASE ((volatile uint32_t *)0x40bf0000)
#define LOG_TEXT ((volatile char *)0x40bf0010)
#define LOG_SIZE 0xe000
static void log_cb(lv_log_level_t level, const char *buf)
{
	(void)level;
	uint32_t n0 = LOG_BASE[1], n = n0;
	for (const char *p = buf; *p; p++, n++)
		LOG_TEXT[n % LOG_SIZE] = *p;
	LOG_BASE[1] = n;
	clean_range((const void *)LOG_BASE, 8);
	if (n0 % LOG_SIZE <= (n - 1) % LOG_SIZE)        /* no wrap: just what we wrote */
		clean_range((const void *)&LOG_TEXT[n0 % LOG_SIZE], n - n0);
	else
		clean_range((const void *)LOG_TEXT, LOG_SIZE);
}

/* ---- display ------------------------------------------------------------ */
/* FLIP=1: two framebuffers, LVGL DIRECT mode double-buffered; after the last area of
 * a frame, point the scanout at the finished buffer (the base register takes effect
 * at the next frame boundary, wrapper fix #17a) and wait until it has, so LVGL never
 * draws into the buffer being shown: no flicker, no tearing, capped at 60 fps. */
#ifdef LVGLTEST_FLIP
#define FB1 ((uint32_t *)(VIDEO_FRAMEBUFFER_BASE + 0x300000))  /* inside the fb region */
#endif

#define FREEZE_MAGIC 0xF2EE2E00u

static void flush_cb(lv_display_t *disp, const lv_area_t *a, uint8_t *px_map)
{
	uint32_t *buf = (uint32_t *)px_map;
	uint32_t row_bytes = (uint32_t)(a->x2 - a->x1 + 1) * 4;
	for (int32_t y = a->y1; y <= a->y2; y++)
		clean_range(&buf[y * W + a->x1], row_bytes);
	if (lv_display_flush_is_last(disp)) {
#ifdef LVGLTEST_FLIP
		video_framebuffer_dma_base_write((uint32_t)(uintptr_t)buf);
		while (video_framebuffer_dma_base_active_read() != (uint32_t)(uintptr_t)buf)
			;
#endif
		/* Debug freeze: host writes FREEZE_MAGIC to ctrl_scratch to hold here with a
		 * complete frame on screen (and in the scanned-out buffer), so a framebuffer
		 * capture over Etherbone is not a mix of half-drawn frames. */
		while (ctrl_scratch_read() == FREEZE_MAGIC)
			;
	}
	lv_display_flush_ready(disp);
}

/* ---- HUD on the hardware overlay layer (OVL=1, wrapper fix #18) -------------------
 * A second LVGL display (ARGB8888, straight alpha) renders only the perf/memory HUD
 * into its own buffer, which the scanout blends over the bottom strip of the screen.
 * The main display's sysmon labels are hidden (hidden objects do not invalidate, so
 * their once-a-second text updates no longer force repaints of the main screen); a
 * timer copies their text onto the overlay's labels. */
#ifdef LVGLTEST_OVERLAY
#include "src/display/lv_display_private.h"
#define OVW   1024
#define OVH   40
#define OVBUF ((uint32_t *)(VIDEO_FRAMEBUFFER_BASE + 0x600000))   /* inside the 8 MB fb region */

static lv_display_t *main_disp;
static lv_obj_t *ov_perf, *ov_mem;

static void ov_flush_cb(lv_display_t *d, const lv_area_t *a, uint8_t *px_map)
{
	uint32_t *buf = (uint32_t *)px_map;
	uint32_t row_bytes = (uint32_t)(a->x2 - a->x1 + 1) * 4;
	for (int32_t y = a->y1; y <= a->y2; y++)
		clean_range(&buf[y * OVW + a->x1], row_bytes);
	lv_display_flush_ready(d);
}

static lv_obj_t *ov_label(lv_obj_t *parent, lv_align_t align)
{
	lv_obj_t *l = lv_label_create(parent);
	lv_obj_set_style_bg_opa(l, LV_OPA_50, 0);           /* same look as lv_sysmon's */
	lv_obj_set_style_bg_color(l, lv_color_black(), 0);
	lv_obj_set_style_text_color(l, lv_color_white(), 0);
	lv_obj_set_style_pad_all(l, 3, 0);
	lv_label_set_text(l, "");
	lv_obj_align(l, align, 0, 0);
	return l;
}

static void ov_copy(lv_obj_t *dst, lv_obj_t *src)
{
	if (!src)
		return;
	const char *t = lv_label_get_text(src);
	if (strcmp(t, lv_label_get_text(dst)))
		lv_label_set_text(dst, t);
}

static void ov_timer_cb(lv_timer_t *t)
{
	(void)t;
	ov_copy(ov_perf, main_disp->perf_label);
	ov_copy(ov_mem, main_disp->mem_label);
}

static void overlay_init(lv_display_t *disp)
{
	main_disp = disp;
	for (int i = 0; i < OVW * OVH; i++)
		OVBUF[i] = 0;                                  /* fully transparent */
	clean_range(OVBUF, OVW * OVH * 4);

	lv_display_t *ov = lv_display_create(OVW, OVH);    /* main stays the default display */
	lv_display_set_color_format(ov, LV_COLOR_FORMAT_ARGB8888);
	lv_display_set_buffers(ov, OVBUF, NULL, OVW * OVH * 4, LV_DISPLAY_RENDER_MODE_DIRECT);
	lv_display_set_flush_cb(ov, ov_flush_cb);
	lv_sysmon_hide_performance(ov);
	lv_sysmon_hide_memory(ov);
	lv_obj_t *scr = lv_display_get_screen_active(ov);
	lv_obj_set_style_bg_opa(scr, LV_OPA_TRANSP, 0);
	ov_perf = ov_label(scr, LV_ALIGN_BOTTOM_RIGHT);
	ov_mem  = ov_label(scr, LV_ALIGN_BOTTOM_LEFT);
	lv_timer_create(ov_timer_cb, 100, NULL);

	lv_sysmon_hide_performance(disp);
	lv_sysmon_hide_memory(disp);

	video_overlay_enable_write(0);
	video_overlay_base_write((uint32_t)(uintptr_t)OVBUF);
	video_overlay_pos_write((uint32_t)(H - OVH) << 16 | 0);
	video_overlay_size_write((uint32_t)OVH << 16 | OVW);
	video_overlay_enable_write(1);
}
#endif

int main(void)
{
	timer0_en_write(0);
	timer0_reload_write(0xffffffffu);
	timer0_load_write(0xffffffffu);
	timer0_en_write(1);
	tick_ms();

	/* No console output: LiteX's polled uart_write spins forever once the JTAG UART
	 * TX FIFO is full and no host is draining it (it only "worked" while other JTAG
	 * traffic drained the chain via the JTAGPHY SEL bug). Everything goes to the
	 * RAM log instead (tools/lv_log.py). */
	LOG_BASE[0] = 0x31474f4c;  /* "LOG1" */
	LOG_BASE[1] = 0;
	{
		char line[96];
		snprintf(line, sizeof line, "lvgltest: LVGL %d.%d.%d, %dx%d direct mode on fb 0x%08x\n",
		         LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH,
		         W, H, (unsigned)VIDEO_FRAMEBUFFER_BASE);
		log_cb(LV_LOG_LEVEL_USER, line);
	}
	lv_init();                        /* resets LVGL globals: register the log cb after */
	lv_log_register_print_cb(log_cb);
	lv_tick_set_cb(tick_ms);

	/* The scanout base CSR survives firmware reloads (a FLIP=1 run may have left it on
	 * the second buffer): always point it at FB first. */
	video_framebuffer_dma_base_write((uint32_t)(uintptr_t)FB);

	lv_display_t *disp = lv_display_create(W, H);
	lv_display_set_color_format(disp, LV_COLOR_FORMAT_XRGB8888);
#ifdef LVGLTEST_FLIP
	lv_display_set_buffers(disp, FB, FB1, W * H * 4, LV_DISPLAY_RENDER_MODE_DIRECT);
#else
	lv_display_set_buffers(disp, FB, NULL, W * H * 4, LV_DISPLAY_RENDER_MODE_DIRECT);
#endif
	lv_display_set_flush_cb(disp, flush_cb);

#ifdef LVGLTEST_OVERLAY
	overlay_init(disp);
#elif defined(CSR_VIDEO_OVERLAY_BASE)
	video_overlay_enable_write(0);                     /* CSRs survive firmware reloads */
#endif

#if defined(DEMO_BENCHMARK)
	lv_demo_benchmark();
#elif defined(DEMO_MUSIC)
	lv_demo_music();
#else
	lv_demo_widgets();
#endif

	for (;;)
		lv_timer_handler();
	return 0;
}
