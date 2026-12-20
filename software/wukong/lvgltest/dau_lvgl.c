/* DAU (Display Acceleration Unit, fpga-mcu gateware/dau.py) driver for LVGL's
 * software-blend hooks (lv_blend_dau.h). Synchronous: each hooked blend is one DAU
 * op, and the call returns when the pixels are in DDR3.
 *
 * Coherency (no coherent DMA, write-back L1 D$):
 *   before: cbo.clean the source rows (the DAU reads DDR3, not the cache) and the
 *           destination rows (the DAU reads dst for blending; and a dirty line that
 *           straddles the rect edge would otherwise be written back over the DAU's
 *           pixels later);
 *   (destination lines are flushed = cleaned AND invalidated, so nothing needs
 *   doing after the op; see dau_run).
 *
 * Tunables: DAU_MIN_PX (compile time) = smallest area worth the setup + cache
 * maintenance; ctrl_scratch == DAU_OFF_MAGIC (host writes it over Etherbone) turns
 * the DAU off at runtime for A/B comparisons. Counters: DAU CSRs dau_ops / dau_cycles
 * (hardware); dau_sw_fallbacks counts hooks that fell back to software. */
#include <stdint.h>
#include <generated/csr.h>
#include <generated/mem.h>

#include "lvgl.h"
#include "src/draw/sw/blend/lv_draw_sw_blend_private.h"
#include "lv_blend_dau.h"

#ifndef DAU_MIN_PX
#define DAU_MIN_PX 64
#endif
#define DAU_OFF_MAGIC 0xDA00DA00u

enum { K_FILL = 1, K_FILL_OPA, K_FILL_MASK, K_COPY, K_BLEND_ARGB, K_BLEND_OPA };

#define LINE 64
static inline void cbo_clean(uintptr_t a) { asm volatile(".insn i 0x0F, 2, x0, %0, 1" :: "r"(a) : "memory"); }
static inline void cbo_inval(uintptr_t a) { asm volatile(".insn i 0x0F, 2, x0, %0, 0" :: "r"(a) : "memory"); }
static inline void cbo_flush(uintptr_t a) { asm volatile(".insn i 0x0F, 2, x0, %0, 2" :: "r"(a) : "memory"); }
enum { CBO_CLEAN, CBO_INVAL, CBO_FLUSH };

/* Apply a cache op to every line touched by h rows of row_bytes at stride. Rows that
 * are (nearly) back to back are handled as one range. */
static void rows_cbo(uintptr_t p, uint32_t row_bytes, uint32_t stride, uint32_t h, int op)
{
	if (stride < row_bytes + LINE) {
		row_bytes = stride * (h - 1) + row_bytes;
		h = 1;
	}
	for (; h; h--, p += stride) {
		uintptr_t a = p & ~(uintptr_t)(LINE - 1), e = p + row_bytes;
		if (op == CBO_FLUSH)
			for (; a < e; a += LINE) cbo_flush(a);
		else if (op == CBO_INVAL)
			for (; a < e; a += LINE) cbo_inval(a);
		else
			for (; a < e; a += LINE) cbo_clean(a);
	}
	asm volatile("fence" ::: "memory");
}

static inline int in_dram(const void * p)
{
	uintptr_t a = (uintptr_t)p;
	return a >= MAIN_RAM_BASE && a < MAIN_RAM_BASE + MAIN_RAM_SIZE;
}

volatile uint32_t dau_sw_fallbacks;

/* ---- profiling (DAU_STATS=1): read by tools/dau_stats.py over Etherbone -------- */
#ifdef DAU_STATS
#define STATS ((volatile struct dau_stats *)0x40bfe100)   /* above the log ring, below the fb */
struct dau_stats {
	uint32_t magic;               /* "DST1" */
	uint32_t ops[8], px[8];       /* by kind (index 0 unused) */
	uint32_t cyc_clean, cyc_setup, cyc_wait, cyc_inval;   /* CPU cycles in each phase */
	uint32_t hist[6];             /* area: <64 (sw), <256, <1024, <4096, <16384, more */
	uint32_t sw_other;            /* fallbacks for other reasons */
};
static inline uint32_t cyc(void) { uint32_t c; asm volatile("csrr %0, mcycle" : "=r"(c)); return c; }
static uint32_t stats_n, stats_init;
static void stats_hist(int32_t area)
{
	if (!stats_init) {
		stats_init = 1;
		for (unsigned i = 0; i < sizeof(struct dau_stats) / 4; i++)
			((volatile uint32_t *)STATS)[i] = 0;
	}
	int b = area < 64 ? 0 : area < 256 ? 1 : area < 1024 ? 2 : area < 4096 ? 3 : area < 16384 ? 4 : 5;
	STATS->hist[b]++;
}
static void stats_flush(void)
{
	if (++stats_n & 255)
		return;
	STATS->magic = 0x31545344;
	for (uintptr_t a = (uintptr_t)STATS; a < (uintptr_t)(STATS + 1); a += LINE)
		cbo_clean(a);
	asm volatile("fence" ::: "memory");
}
#define T(x) uint32_t x = cyc()
#define ACC(f, t0, t1) (STATS->f += (t1) - (t0))
#else
#define T(x)
#define ACC(f, t0, t1)
#define stats_hist(a)
#define stats_flush()
#endif

static int dau_usable(const void * dst, int32_t w, int32_t h)
{
	stats_hist(w * h);
	if (w * h < DAU_MIN_PX || ((uintptr_t)dst & 3) || !in_dram(dst))
		return 0;
	return ctrl_scratch_read() != DAU_OFF_MAGIC;
}

/* One DAU op per call, split into row chunks of about DAU_CHUNK bytes of destination
 * that go through the DAU's queue slot: the CPU flushes chunk k+1's lines while the
 * DAU draws chunk k, so cache maintenance hides behind DAU time on big areas.
 *
 * Destination lines are flushed (clean + invalidate) *before* the op and not touched
 * after: while the DAU runs, the CPU only polls a CSR (uncached), so nothing pulls
 * those lines back into the D$. A line shared between two chunks (packed buffers) is
 * already gone after the first chunk's flush, so the second flush cannot write stale
 * data over pixels the DAU is writing. Sources are only cleaned, and stay valid
 * because we return only when every chunk is done. */
#ifndef DAU_CHUNK
#define DAU_CHUNK (16 * 1024)
#endif

/* Flow control uses the DAU's completed-op counter (dau_ops), never the instantaneous
 * status bits: the CPU's peripheral bus can let a CSR read overtake an earlier CSR
 * write (AXI read/write channels are independent), so a status poll right after
 * op.start may report a free slot / idle engine from *before* the start landed --
 * and a start that arrives while the queue slot is full is dropped (by design). A
 * stale dau_ops read can only show fewer completions, so "at most one op outstanding
 * before issuing" and "completed == issued" are safe however reads are reordered.
 * With <= 1 op in flight when a start lands, the queue slot is free. */
static uint32_t dau_issued;
static int dau_issued_valid;

static void dau_run(int kind, void * dst, int32_t dst_stride, const void * src, int32_t src_stride,
                    uint32_t src_row_bytes, int32_t w, int32_t h, uint32_t color, uint32_t opa)
{
	if (!dau_issued_valid) {                       /* engine idle here (all earlier ops waited for) */
		dau_issued = dau_ops_read();
		dau_issued_valid = 1;
	}
	int32_t rows = DAU_CHUNK / (w * 4);
	if (rows < 1)
		rows = 1;
	dau_dst_stride_write(dst_stride);
	dau_src_stride_write(src_stride);
	dau_color_write(color);
	dau_opa_write(opa);
	for (int32_t y = 0; y < h; y += rows) {
		int32_t n = h - y < rows ? h - y : rows;
		uintptr_t d = (uintptr_t)dst + (uintptr_t)(y * dst_stride);
		uintptr_t s = src ? (uintptr_t)src + (uintptr_t)(y * src_stride) : 0;
		T(t0);
		if (s)
			rows_cbo(s, src_row_bytes, src_stride, n, CBO_CLEAN);
		rows_cbo(d, w * 4, dst_stride, n, CBO_FLUSH);
		T(t1);
		while (dau_issued - dau_ops_read() > 1)   /* at most one op in flight */
			;
		T(t2);
		dau_dst_addr_write((uint32_t)d);
		dau_src_addr_write((uint32_t)s);
		dau_size_write(((uint32_t)n << 16) | (uint32_t)w);
		dau_op_write(kind | (1 << 8));
		dau_issued++;
		T(t3);
		ACC(cyc_clean, t0, t1); ACC(cyc_wait, t1, t2); ACC(cyc_setup, t2, t3);
	}
	T(t4);
	while (dau_ops_read() != dau_issued)
		;
	T(t5);
	ACC(cyc_wait, t4, t5);
#ifdef DAU_POST_INVAL   /* old scheme: clean before + inval after; flush-before makes it unnecessary */
	rows_cbo((uintptr_t)dst, w * 4, dst_stride, h, CBO_INVAL);
	T(t6);
	ACC(cyc_inval, t5, t6);
#endif
#ifdef DAU_STATS
	STATS->ops[kind]++;
	STATS->px[kind] += (uint32_t)(w * h);
#endif
	stats_flush();
}

int lv_dau_fill(struct _lv_draw_sw_blend_fill_dsc_t * d, uint32_t dest_px_size, int variant)
{
	if (dest_px_size != 4 || !dau_usable(d->dest_buf, d->dest_w, d->dest_h))
		goto sw;
	if (variant >= 2 && !in_dram(d->mask_buf))
		goto sw;
	uint32_t color = ((uint32_t)d->color.red << 16) | ((uint32_t)d->color.green << 8) | d->color.blue;
	switch (variant) {
	case 0: dau_run(K_FILL, d->dest_buf, d->dest_stride, 0, 0, 0, d->dest_w, d->dest_h, color, 255); break;
	case 1: dau_run(K_FILL_OPA, d->dest_buf, d->dest_stride, 0, 0, 0, d->dest_w, d->dest_h, color, d->opa); break;
	case 2: dau_run(K_FILL_MASK, d->dest_buf, d->dest_stride, d->mask_buf, d->mask_stride, d->dest_w,
	                d->dest_w, d->dest_h, color, 255); break;
	default: dau_run(K_FILL_MASK, d->dest_buf, d->dest_stride, d->mask_buf, d->mask_stride, d->dest_w,
	                 d->dest_w, d->dest_h, color, d->opa); break;
	}
	return LV_RESULT_OK;
sw:
	dau_sw_fallbacks++;
	return LV_RESULT_INVALID;
}

int lv_dau_image(struct _lv_draw_sw_blend_image_dsc_t * d, uint32_t dest_px_size,
                 uint32_t src_px_size, int variant)
{
	if (dest_px_size != 4 || src_px_size != 4 || ((uintptr_t)d->src_buf & 3) ||
	    !in_dram(d->src_buf) || !dau_usable(d->dest_buf, d->dest_w, d->dest_h)) {
		dau_sw_fallbacks++;
		return LV_RESULT_INVALID;
	}
	static const uint8_t kinds[4] = { K_COPY, K_BLEND_OPA, K_BLEND_ARGB, K_BLEND_ARGB };
	uint32_t opa = (variant == 0 || variant == 2) ? 255 : d->opa;
	dau_run(kinds[variant], d->dest_buf, d->dest_stride, d->src_buf, d->src_stride, d->dest_w * 4,
	        d->dest_w, d->dest_h, 0, opa);
	return LV_RESULT_OK;
}
