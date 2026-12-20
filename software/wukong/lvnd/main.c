/* lvnd: LVGL on the Orange Pi RV2, shown on the Wukong FPGA's HDMI over the network.
 *
 *   ./lvnd [benchmark|widgets|music] [-h 192.168.0.51] [-p 5000] [-8] [-t /dev/input/event0|none]
 *          [-m pix3|pix|fills|text [-G us]] [-c] [-E [-I iface] [-M fpga-mac] [-Q]] [-T file]
 *   -T   per-frame timeline: binary events (struct tlev) for tools/lvnd_timeline.py
 *   -E   raw EtherType 0x88B5 on iface (-I, default end1) instead of UDP: no IPv4/UDP headers,
 *        payload up to 1500 B per packet (UDP: 1472); -M FPGA MAC (10:e2:d5:00:00:00);
 *        -Q PACKET_QDISC_BYPASS (skip the kernel's queueing layer)
 *
 * LVGL renders in DIRECT mode into a full 1024x600 XRGB8888 frame held here. Each frame's
 * dirty rectangles are sent to the FPGA's network display receiver (gateware/netdisp.py)
 * as row runs (RGB565 by default, -8 for XRGB8888), into buffer f%3, followed by FLIP.
 * Triple buffering: buffer f%3 was last written three frames ago, so it also receives the
 * previous two frames' dirty rectangles. Before drawing frame f we wait for frame f-2's
 * flip-done reply (so the target buffer is not on screen). A reply counting fewer
 * packets than sent forces the next three frames to full-screen updates.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sched.h>
#include <sys/socket.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <time.h>
#include <unistd.h>

#include "lvgl.h"
#include "demos/lv_demos.h"
#include "src/draw/lv_draw_private.h"
#include "src/draw/lv_draw_rect.h"
#include "src/draw/lv_draw_label_private.h"
#include "src/draw/lv_draw_buf_private.h"
#include "src/font/lv_font.h"
#include "wukong_csr.h"

#define W 1024
#define H 600
#define MAGIC 0x4644
enum { OP_565 = 1, OP_8888 = 2, OP_FLIP = 3, OP_REGSEQ = 5, OP_DAU = 6 };
enum { RS_WRITE = 1, RS_READ = 2, RS_WAIT = 3, RS_DELAY = 4 };
enum { DAU_FILL = 1, DAU_FILL_OPA = 2, DAU_FILL_MASK = 3, DAU_COPY = 4, DAU_BLEND_ARGB = 5 };
/* Framebuffers on the FPGA (wrapper fix #20 defaults) and their stride */
static const uint32_t FBADDR[3] = { 0x40c00000u, 0x40f00000u, 0x41800000u };
#define STRIDE 4096u
#define ATLAS_ROWS 2048                           /* glyph atlas (-m text): 8 MB of the heap */
#define ATLAS_W    4096                           /* bytes per heap row = netdisp stride */

/* Encoding modes (-m):
 *   pix3   re-send the dirty rects of the last 3 frames as pixels (original scheme)
 *   pix    sync the target buffer on the FPGA (DAU copy of the previous 2 frames' dirty rects
 *          from the newest complete buffer), then send this frame's dirty rects as pixels
 *   fills  same sync, then DAU commands for every plain fill task, pixel patches only for
 *          the areas of tasks the DAU cannot reproduce
 *   text   fills + text: every glyph of a label task becomes a DAU FILL_MASK from an A8
 *          glyph atlas kept in the FPGA's resource heap (netdisp buf 3); implies -c.
 *          -G us: per-frame budget of predicted DAU time for glyph ops (default 3000);
 *          a denser frame sends its labels as pixels instead (0 = never)                   */
enum { MODE_PIX3, MODE_PIX, MODE_FILLS, MODE_TEXT };
static int mode = MODE_PIX3;
/* -c (pix/fills): DAU ops as compact op-6 records (20 B, hardware command FIFO) instead of
 * REGSEQ register steps, and no per-frame fence: every DAU op is clipped so it never
 * touches a pixel that this frame's patches write, so DAU ops and pixel packets may land
 * in any order; the FPGA holds the FLIP until the frame's DAU ops are done. */
static int compact;

struct __attribute__((packed)) hdr {
	uint16_t magic; uint8_t ver, op;
	uint16_t frame, seq, x, y, n; uint8_t buf, flags;
};
struct __attribute__((packed)) reply {
	uint16_t magic; uint8_t ver, op; uint16_t frame, got; uint32_t drops, rxp;
};

static uint32_t fb[W * H];
static int sock, use8888;

/* dirty rectangle history: [0] = current frame, [1], [2] = previous frames */
#define MAXR 64
struct rlist { int n, full; lv_area_t a[MAXR]; };
static struct rlist hist[3];
static unsigned frame_no, short_frames, full_left = 3;
static int done_frame = -1;                    /* newest frame index whose FLIP reply arrived */
static unsigned flip_timeouts;                 /* FLIP replies given up on after 200 ms */
static unsigned long long xsend_retries;       /* control packets the kernel refused at first */
static uint64_t sock_rx_pkts, sock_rx_drops;   /* -E: PACKET_STATISTICS, accumulated */
static uint64_t bytes_sent, pkts_sent;
static uint64_t bytes_cmd, bytes_patch, n_fill_ops, n_copy_ops, n_unsup;
static uint64_t bytes_upload;                  /* glyph atlas uploads (part of bytes_cmd) */
static unsigned frame_pkts[65536];             /* pixel packets sent per frame id */

/* SIGUSR1 toggles a pause: no rendering or sending while paused, so the FPGA keeps
 * showing one finished frame (for clean framebuffer captures over Etherbone). */
static volatile sig_atomic_t paused, dump_req;
static void on_usr1(int sig) { (void)sig; paused = !paused; }
static void on_usr2(int sig) { (void)sig; dump_req = 1; }   /* write the local frame to /tmp */
static volatile sig_atomic_t term_req;
static void on_term(int sig) { (void)sig; term_req = 1; }   /* flush the -T timeline, then exit */

static uint32_t tick_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static uint64_t now_ns(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

/* ---- -T timeline: one 32-byte event per step, joined per frame by tools/lvnd_timeline.py.
 * Reply events carry the frame the reply is for; the others the frame being built. */
enum { TL_START, TL_RENDER, TL_FLUSH, TL_WAITED, TL_SENT, TL_REPLY, TL_FLIP_TMO, TL_RS_TMO, TL_CREDIT };
struct tlev { uint32_t type, frame; uint64_t t; uint32_t a, b, c, d; };
static FILE *tl_f;
static int tl_freq_fd[2] = { -1, -1 };
static void tl(uint32_t type, uint32_t frame, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
	if (!tl_f) return;
	struct tlev e = { type, frame, now_ns(), a, b, c, d };
	fwrite(&e, sizeof e, 1, tl_f);
}
static uint32_t tl_khz(int cl)                   /* current frequency of cluster cl (cpu0-3 / cpu4-7) */
{
	char b[16];
	ssize_t n = tl_freq_fd[cl] >= 0 ? pread(tl_freq_fd[cl], b, sizeof b - 1, 0) : -1;
	if (n <= 0) return 0;
	b[n] = 0;
	return (uint32_t)strtoul(b, NULL, 10);
}

static int rect_in(const lv_area_t *in, const lv_area_t *out)   /* in fully inside out */
{
	return in->x1 >= out->x1 && in->y1 >= out->y1 && in->x2 <= out->x2 && in->y2 <= out->y2;
}

static void add_rect(struct rlist *l, const lv_area_t *a)
{
	if (l->full)
		return;
	if (l->n == MAXR) { l->full = 1; return; }
	l->a[l->n++] = *a;
}

/* transport: UDP (connected socket) or raw EtherType (AF_PACKET, SOCK_DGRAM) */
#define ETHERTYPE_NETDISP 0x88B5
static int raw_mode;
static struct sockaddr_ll dst_ll;
static int max_data = 1456;                     /* payload bytes after our 16-byte header */
static void xsend(const void *b, size_t n)
{
	/* a FLIP refused with ENOBUFS (full NIC queue) would otherwise vanish silently */
	for (;;) {
		ssize_t r = raw_mode ? sendto(sock, b, n, 0, (struct sockaddr *)&dst_ll, sizeof dst_ll)
				     : send(sock, b, n, 0);
		if (r >= 0 || (errno != ENOBUFS && errno != EAGAIN)) return;
		xsend_retries++;
	}
}

/* packet batch for sendmmsg */
#define BATCH 64
static uint8_t pkbuf[BATCH][16 + 1484];
static struct iovec iov[BATCH];
static struct mmsghdr mm[BATCH];
static int nb;

static void flush_batch(void)
{
	int sent = 0;
	while (sent < nb) {
		int r = sendmmsg(sock, mm + sent, nb - sent, 0);
		if (r < 0) { if (errno == ENOBUFS || errno == EAGAIN || errno == EINTR) continue; perror("sendmmsg"); exit(1); }
		sent += r;
	}
	nb = 0;
}

static unsigned send_rect(const lv_area_t *a, uint16_t fid, int buf, unsigned seq)
{
	int bpp = use8888 ? 4 : 2, run = max_data / bpp;
	unsigned n_pk = 0;
	for (int y = a->y1; y <= a->y2; y++)
		for (int x0 = a->x1; x0 <= a->x2; x0 += run) {
			int n = a->x2 - x0 + 1 < run ? a->x2 - x0 + 1 : run;
			uint8_t *p = pkbuf[nb];
			struct hdr h = { MAGIC, 1, use8888 ? OP_8888 : OP_565, fid, (uint16_t)(seq + n_pk), x0, y, n, buf, 0 };
			memcpy(p, &h, sizeof h);
			const uint32_t *src = &fb[y * W + x0];
			if (use8888) {
				memcpy(p + 16, src, n * 4);
			} else {
				uint16_t *d = (uint16_t *)(p + 16);
				for (int i = 0; i < n; i++) {
					uint32_t c = src[i];
					d[i] = (c >> 8 & 0xf800) | (c >> 5 & 0x07e0) | (c >> 3 & 0x001f);
				}
			}
			iov[nb].iov_base = p; iov[nb].iov_len = 16 + n * bpp;
			mm[nb].msg_hdr.msg_iov = &iov[nb]; mm[nb].msg_hdr.msg_iovlen = 1;
			mm[nb].msg_hdr.msg_name = raw_mode ? &dst_ll : NULL;
			mm[nb].msg_hdr.msg_namelen = raw_mode ? sizeof dst_ll : 0;
			bytes_sent += 16 + n * bpp; pkts_sent++; n_pk++;
			if (++nb == BATCH)
				flush_batch();
		}
	return n_pk;
}

/* heap rows y0..y0+h-1, bytes [bx0, bx1) of the atlas mirror -> op 2 packets to buf 3
 * (raw bytes, x in 4-byte words). Counted towards the frame like pixel packets, so a lost
 * upload shows up as a short frame (and the atlas is rebuilt, see flush_cb). */
static unsigned send_heap_rows(const uint8_t (*rows)[ATLAS_W], int y0, int h, int bx0, int bx1,
			       uint16_t fid, unsigned seq)
{
	int run = max_data / 4, w0 = bx0 / 4, w1 = (bx1 + 3) / 4;
	unsigned n_pk = 0;
	for (int y = y0; y < y0 + h; y++)
		for (int x0 = w0; x0 < w1; x0 += run) {
			int n = w1 - x0 < run ? w1 - x0 : run;
			uint8_t *p = pkbuf[nb];
			struct hdr hd = { MAGIC, 1, OP_8888, fid, (uint16_t)(seq + n_pk), x0, y, n, 3, 0 };
			memcpy(p, &hd, sizeof hd);
			memcpy(p + 16, &rows[y][x0 * 4], n * 4);
			iov[nb].iov_base = p; iov[nb].iov_len = 16 + n * 4;
			mm[nb].msg_hdr.msg_iov = &iov[nb]; mm[nb].msg_hdr.msg_iovlen = 1;
			mm[nb].msg_hdr.msg_name = raw_mode ? &dst_ll : NULL;
			mm[nb].msg_hdr.msg_namelen = raw_mode ? sizeof dst_ll : 0;
			bytes_sent += 16 + n * 4; bytes_cmd += 16 + n * 4; bytes_upload += 16 + n * 4;
			pkts_sent++; n_pk++;
			if (++nb == BATCH)
				flush_batch();
		}
	return n_pk;
}

/* A FLIP reply, matched to its frame by id. Flips complete in order, so a reply for a
 * later frame also covers earlier ones whose reply (or FLIP) was lost. Counting replies
 * instead (before 2026-12-05) turned one lost reply into double buffering for the rest
 * of the run: netdisp_bench XRGB8888 fell from 48 to 30 fps that way. */
static void note_flip(uint16_t rfid, uint16_t got)
{
	if (frame_no == 0)
		return;
	unsigned last = frame_no - 1;
	uint16_t lfid = last % 65535 + 1;
	int rf = (int)last - (int)(((unsigned)lfid + 65535u - rfid) % 65535u);
	tl(TL_REPLY, (uint32_t)rf, got, frame_pkts[rfid], (uint32_t)(rf - done_frame - 1), 0);
	if (rf <= done_frame)
		return;
	if (rf - done_frame > 1) {                     /* replies of earlier frames lost */
		short_frames += rf - done_frame - 1; full_left = 3;
	}
	done_frame = rf;
	if (got != frame_pkts[rfid]) { short_frames++; full_left = 3; }
}

static void wait_flip_done(int f)
{
	while (done_frame < f) {
		struct pollfd pf = { sock, POLLIN, 0 };
		if (poll(&pf, 1, 200) <= 0) {           /* lost reply: don't hang forever */
			short_frames++; full_left = 3; done_frame = f; flip_timeouts++;
			tl(TL_FLIP_TMO, (uint32_t)f, 0, 0, 0, 0);
			break;
		}
		struct reply rp;
		if (recv(sock, &rp, sizeof rp, 0) < (ssize_t)sizeof rp || rp.op != (0x80 | OP_FLIP))
			continue;
		note_flip(rp.frame, rp.got);
	}
}

static void check_reply_counts(void)
{
	/* non-blocking: consume any replies already there */
	struct reply rp;
	while (recv(sock, &rp, sizeof rp, MSG_DONTWAIT) == (ssize_t)sizeof rp)
		if (rp.op == (0x80 | OP_FLIP))
			note_flip(rp.frame, rp.got);
}

/* ---- draw task observer: a draw unit that never takes tasks, only records them ---- */
enum { T_FILL, T_UNSUP, T_GLYPH, T_LABEL, T_SKIP };
/* T_GLYPH: gi = glyph cache index, (ox, oy) = offset of a.x1/a.y1 inside the glyph box.
 * T_LABEL: a label task's area, followed by its glyph/fill records (lab = 1); used as the
 * label's pixel patch when the frame falls back (see glyph_budget_us), else skipped. */
struct trec { uint8_t kind, opa, lab; uint32_t color; lv_area_t a; int gi; int16_t ox, oy; };
#define MAXT 16384                                /* a screen of text is a few thousand glyphs */
static struct trec trecs[MAXT];
static int ntrec, trec_overflow;

static int area_and(lv_area_t *r, const lv_area_t *a, const lv_area_t *b)
{
	r->x1 = a->x1 > b->x1 ? a->x1 : b->x1;  r->y1 = a->y1 > b->y1 ? a->y1 : b->y1;
	r->x2 = a->x2 < b->x2 ? a->x2 : b->x2;  r->y2 = a->y2 < b->y2 ? a->y2 : b->y2;
	return r->x1 <= r->x2 && r->y1 <= r->y2;
}

/* ---- glyph atlas (-m text) -----------------------------------------------------------
 * A8 glyph masks live in the FPGA's resource heap (netdisp buf 3, CSR stride 4096), shelf
 * packed; `atlas` is the host's mirror of those rows. Glyphs are uploaded (op 2 to buf 3)
 * in the frame that first uses them, before that frame's patches and DAU records; the
 * receiver parses in order, so an upload is in DRAM before a record that reads it is
 * queued. Slots are only ever reused after an atlas reset, and a reset waits until no
 * queued DAU op can still read the old contents (see atlas_reset callers). */
static uint8_t atlas[ATLAS_ROWS][ATLAS_W];
struct glyph { const void *font; uint32_t gid; uint16_t w, h; int16_t ax, ay; uint8_t *bm; int next; };
#define MAXGLYPH 16384
#define GHASH    4096
static struct glyph glyphs[MAXGLYPH];
static int nglyph, ghead[GHASH];
struct shelf { int y, h, x, dx0, dx1; };          /* dx0 < dx1: bytes to upload this frame */
#define MAXSHELF 1024
static struct shelf shelves[MAXSHELF];
static int nshelf, shelf_y;
static uint64_t n_glyph_ops, n_glyph_unsup, n_atlas_reset;
/* Dense-text fallback (-G us): predicted DAU time of a frame's glyph ops, from the measured
 * cost model FILL_MASK ~ 65 + 11.4 h + 1.15 w h cycles at 100 MHz (dau_opcost.py,
 * 2026-12-05). Above the budget the frame's labels go out as pixels, and the next
 * TEXT_SKIP frames don't walk labels at all (the walk itself costs ~3 us/glyph on the
 * main thread); then the glyph path is tried again. 0 = never fall back. */
#define TEXT_SKIP 30
static int glyph_budget_us = 3000, text_skip;
static double frame_glyph_cyc, win_glyph_us_max, win_glyph_us_sum;
static uint64_t n_text_pix_frames;
static uint64_t iter_ns, plan_ns, iter_ns_last, plan_ns_last;   /* encoder cost on the main thread */
static unsigned atlas_short_seen;

static void atlas_reset(void)
{
	for (int i = 0; i < nglyph; i++) glyphs[i].ax = -1;
	nshelf = 0; shelf_y = 0;
	n_atlas_reset++;
}

/* place glyph gi in the atlas (copying its bitmap into the mirror); -1 if full */
static int atlas_place(int gi)
{
	struct glyph *g = &glyphs[gi];
	int aw = (g->w + 3) & ~3;                     /* 4-byte aligned slots: whole-word uploads */
	struct shelf *s = NULL;
	for (int i = 0; i < nshelf; i++)
		if (shelves[i].h >= g->h && shelves[i].h <= g->h + g->h / 4 + 2 && shelves[i].x + aw <= ATLAS_W) {
			s = &shelves[i];
			break;
		}
	if (!s) {
		if (nshelf == MAXSHELF || shelf_y + g->h > ATLAS_ROWS) return -1;
		s = &shelves[nshelf++];
		*s = (struct shelf){ shelf_y, g->h, 0, 0, 0 };
		shelf_y += g->h;
	}
	g->ax = (int16_t)s->x; g->ay = (int16_t)s->y;
	for (int r = 0; r < g->h; r++)
		memcpy(&atlas[s->y + r][s->x], g->bm + r * g->w, g->w);
	if (s->dx0 == s->dx1) s->dx0 = s->x;
	s->x += aw;
	s->dx1 = s->x;
	return 0;
}

/* glyph cache lookup; on a miss fetch the A8 bitmap from the font (the same call the SW
 * renderer uses, so the masks are identical). -1: cannot be cached (draw it as pixels). */
static int glyph_get(lv_font_glyph_dsc_t *gd)
{
	const void *font = gd->resolved_font;
	uint32_t gid = gd->gid.index;
	unsigned hsh = ((uint32_t)(uintptr_t)font * 2654435761u ^ gid * 40503u) % GHASH;
	for (int i = ghead[hsh]; i >= 0; i = glyphs[i].next)
		if (glyphs[i].font == font && glyphs[i].gid == gid) return i;
	if (nglyph == MAXGLYPH || gd->box_w > 255 || gd->box_h > 255) return -1;
	lv_font_glyph_dsc_t gc = *gd;
	gc.req_raw_bitmap = 0;                         /* A1..A4 are expanded to A8 */
	lv_draw_buf_t *db = lv_draw_buf_create(gd->box_w, gd->box_h, LV_COLOR_FORMAT_A8, LV_STRIDE_AUTO);
	if (!db) return -1;
	const lv_draw_buf_t *res = lv_font_get_glyph_bitmap(&gc, db);
	uint8_t *bm = res ? malloc((size_t)gd->box_w * gd->box_h) : NULL;
	if (bm)
		for (int r = 0; r < gd->box_h; r++)
			memcpy(bm + r * gd->box_w, res->data + r * res->header.stride, gd->box_w);
	lv_draw_buf_destroy(db);
	if (!bm) return -1;
	struct glyph *g = &glyphs[nglyph];
	*g = (struct glyph){ font, gid, gd->box_w, gd->box_h, -1, -1, bm, ghead[hsh] };
	ghead[hsh] = nglyph;
	return nglyph++;
}

/* label iteration callback: one call per glyph (or per underline/selection fill) */
static void obs_glyph_cb(lv_draw_task_t *t, lv_draw_glyph_dsc_t *gd, lv_draw_fill_dsc_t *fd, const lv_area_t *fa)
{
	if (ntrec >= MAXT) { trec_overflow = 1; return; }
	struct trec *r = &trecs[ntrec];
	if (gd) {
		if (gd->format == LV_FONT_GLYPH_FORMAT_NONE) {   /* placeholder box for a missing glyph */
			if (gd->bg_coords && area_and(&r->a, gd->bg_coords, &t->clip_area)) {
				r->kind = T_UNSUP; r->lab = 1; ntrec++; n_glyph_unsup++;
			}
			return;
		}
		if (gd->opa <= LV_OPA_MIN || !area_and(&r->a, gd->letter_coords, &t->clip_area))
			return;
		int gi = -1;
		if (gd->format >= LV_FONT_GLYPH_FORMAT_A1 && gd->format <= LV_FONT_GLYPH_FORMAT_A8 &&
		    gd->rotation % 3600 == 0 && gd->outline_stroke_width <= 0)
			gi = glyph_get(gd->g);
		if (gi < 0) { r->kind = T_UNSUP; r->lab = 1; ntrec++; n_glyph_unsup++; return; }
		r->kind = T_GLYPH; r->gi = gi; r->lab = 1;
		frame_glyph_cyc += 65 + 11.4 * lv_area_get_height(&r->a) + 1.15 * lv_area_get_size(&r->a);
		r->ox = (int16_t)(r->a.x1 - gd->letter_coords->x1);
		r->oy = (int16_t)(r->a.y1 - gd->letter_coords->y1);
		r->opa = gd->opa >= LV_OPA_MAX ? 255 : gd->opa;
		r->color = (uint32_t)gd->color.red << 16 | (uint32_t)gd->color.green << 8 | gd->color.blue;
		ntrec++;
	} else if (fd && fa) {                            /* underline / strikethrough / selection */
		if (fd->opa <= LV_OPA_MIN || !area_and(&r->a, fa, &t->clip_area))
			return;
		r->kind = T_FILL; r->lab = 1;
		r->opa = fd->opa >= LV_OPA_MAX ? 255 : fd->opa;
		r->color = (uint32_t)fd->color.red << 16 | (uint32_t)fd->color.green << 8 | fd->color.blue;
		ntrec++;
	}
}

static int32_t obs_evaluate(lv_draw_unit_t *u, lv_draw_task_t *t)
{
	(void)u;
	if (!t->target_layer || t->target_layer->parent)
		return 0;                         /* only the screen layer (inner layers -> LAYER task) */
	if (ntrec >= MAXT) { trec_overflow = 1; return 0; }
	if (mode == MODE_TEXT && t->type == LV_DRAW_TASK_TYPE_LABEL && t->opa >= LV_OPA_MAX && !text_skip) {
		struct trec *m = &trecs[ntrec];
		if (!area_and(&m->a, &t->_real_area, &t->clip_area))
			return 0;
		m->kind = T_LABEL; m->lab = 0;
		ntrec++;
		/* walk the glyphs exactly as lv_draw_sw_label will (same iterator, same coords).
		 * Keep the label's line hint: without it every task of a long scrolled label
		 * re-measures all lines from the top (render 5 -> 20 ms in "Screen sized text").
		 * The SW draw threads already share that hint between tasks of one label. */
		const lv_draw_label_dsc_t *d = t->draw_dsc;
		if (d->opa > LV_OPA_MIN) {
			uint64_t t0 = now_ns();
			lv_draw_label_iterate_characters(t, d, &t->area, obs_glyph_cb);
			iter_ns += now_ns() - t0;
		}
		return 0;
	}
	struct trec *r = &trecs[ntrec];
	if (t->type == LV_DRAW_TASK_TYPE_FILL) {
		const lv_draw_fill_dsc_t *d = t->draw_dsc;
		if (d->radius == 0 && d->grad.dir == LV_GRAD_DIR_NONE && t->opa >= LV_OPA_MAX) {
			if (d->opa <= LV_OPA_MIN)
				return 0;                 /* invisible */
			if (!area_and(&r->a, &t->area, &t->clip_area))
				return 0;
			r->kind = T_FILL; r->lab = 0;
			r->opa = d->opa >= LV_OPA_MAX ? 255 : d->opa;
			r->color = (uint32_t)d->color.red << 16 | (uint32_t)d->color.green << 8 | d->color.blue;
			ntrec++;
			return 0;
		}
	}
	if (!area_and(&r->a, &t->_real_area, &t->clip_area))
		return 0;
	r->kind = T_UNSUP; r->lab = 0;
	ntrec++;
	return 0;
}

static int32_t obs_dispatch(lv_draw_unit_t *u, lv_layer_t *layer) { (void)u; (void)layer; return LV_DRAW_UNIT_IDLE; }

/* ---- REGSEQ packets (DAU ops as register steps) ------------------------------------ */
struct step { uint32_t kind, addr, value, mask; };
#define MAXSTEPS 90
static struct step steps[MAXSTEPS];
static int nst;
static uint16_t rs_frame = 1;

static uint16_t rs_last = 0;
static void rs_flush(void)
{
	if (!nst) return;
	rs_last = rs_frame;
	flush_batch();                            /* keep packet order: pixels queued before */
	uint8_t pkt[16 + sizeof steps];
	struct hdr h = { MAGIC, 1, OP_REGSEQ, rs_frame++, 0, 0, 0, (uint16_t)nst, 0, 0 };
	memcpy(pkt, &h, 16);
	memcpy(pkt + 16, steps, nst * sizeof(struct step));
	xsend(pkt, 16 + nst * sizeof(struct step));
	bytes_cmd += 16 + nst * sizeof(struct step);
	bytes_sent += 16 + nst * sizeof(struct step);
	nst = 0;
}
static void rs_step(uint32_t kind, uint32_t addr, uint32_t value, uint32_t mask)
{
	if (nst == MAXSTEPS) rs_flush();
	steps[nst++] = (struct step){ kind, addr, value, mask };
}
static void dau_op(int kind, uint32_t dst, uint32_t src, int w, int h, uint32_t color, uint32_t opa)
{
	if (nst > MAXSTEPS - 9) rs_flush();       /* keep one op's steps in one packet */
	rs_step(RS_WRITE, CSR_DAU_DST_ADDR, dst, 0);
	rs_step(RS_WRITE, CSR_DAU_DST_STRIDE, STRIDE, 0);
	rs_step(RS_WRITE, CSR_DAU_SRC_ADDR, src, 0);
	rs_step(RS_WRITE, CSR_DAU_SRC_STRIDE, STRIDE, 0);
	rs_step(RS_WRITE, CSR_DAU_SIZE, (uint32_t)h << 16 | (uint32_t)w, 0);
	rs_step(RS_WRITE, CSR_DAU_COLOR, color, 0);
	rs_step(RS_WRITE, CSR_DAU_OPA, opa, 0);
	rs_step(RS_WAIT, CSR_DAU_STATUS, 2, 2);  /* queue slot free (can_accept) */
	rs_step(RS_WRITE, CSR_DAU_OP, (uint32_t)kind | 1u << 8, 0);
}
static unsigned long long fence_us;
/* The parser waits until the DAU is idle -- and so must we: if pixel patches were sent
 * behind a long DAU wait, they would pile up in the receiver's 8 KB buffer and be dropped
 * (seen 2026-12-04: hundreds of short frames = visible tearing). So wait for the REGSEQ
 * reply (sent after its final WAIT) before streaming the patches. Flip replies that arrive
 * meanwhile are counted like in check_reply_counts. */
static void rs_sync(void);
static void dau_fence(void)
{
	rs_step(RS_WAIT, CSR_DAU_STATUS, 0, 1);
	rs_sync();
}
/* send the queued REGSEQ steps and wait for that packet's reply (FLIP replies that arrive
 * meanwhile are counted); the time spent goes to fence_us */
static void rs_sync(void)
{
	rs_flush();
	struct timespec t0, t1;
	clock_gettime(CLOCK_MONOTONIC, &t0);
	for (;;) {
		struct pollfd pf = { sock, POLLIN, 0 };
		if (poll(&pf, 1, 200) <= 0) { short_frames++; full_left = 3; tl(TL_RS_TMO, frame_no, rs_last, 0, 0, 0); break; }
		uint8_t r[16 + 4 * 32];
		ssize_t n = recv(sock, r, sizeof r, 0);
		if (n < 16) continue;
		if (r[3] == (0x80 | OP_FLIP)) {
			note_flip(r[4] | r[5] << 8, r[6] | r[7] << 8);
		} else if (r[3] == (0x80 | OP_REGSEQ) && (uint16_t)(r[4] | r[5] << 8) == rs_last)
			break;
	}
	clock_gettime(CLOCK_MONOTONIC, &t1);
	fence_us += (t1.tv_sec - t0.tv_sec) * 1000000ull + (t1.tv_nsec - t0.tv_nsec) / 1000;
}

/* ---- compact DAU ops (netdisp op 6) ---------------------------------------------- */
struct __attribute__((packed)) drec { uint32_t w0, w1, w2, w3, color; };
#define DREC_PER_PKT ((1472 - 16) / 20)
#define MAXDREC 32768
static struct drec drecs[MAXDREC];
static int ndrec;
static uint64_t n_drec, n_conv, n_replan;
static int drec_max;                              /* most records in one frame */
static int drec_first;
static FILE *drec_log;                            /* -R file: every record sent, with frame id */                            /* -C: records before the patches (old order) */

static void drec_add(int kind, int dbuf, const lv_area_t *a, int sbuf, int sx, int sy,
		     uint32_t color, uint32_t opa)
{
	drecs[ndrec++] = (struct drec){
		(uint32_t)kind | (uint32_t)dbuf << 8 | (uint32_t)sbuf << 10 | opa << 16,
		(uint32_t)a->x1 | (uint32_t)a->y1 << 16,
		(uint32_t)lv_area_get_width(a) | (uint32_t)lv_area_get_height(a) << 16,
		(uint32_t)sx | (uint32_t)sy << 16, color };
}

/* returns the packets sent: they count towards the frame (FLIP reply `got`), so a lost
 * record packet is detected like a lost pixel packet */
/* Credit flow control for the receiver's 512-record DAU FIFO. When the FIFO is full the
 * parser waits, packets pile up in the 8 KB receive buffer and get dropped -- including
 * the FLIP right behind the records, which then costs a 200 ms reply timeout (seen
 * 2026-12-05: text mode, ~1400 glyph records/frame, 13 fps in "Screen sized text").
 * dau_unconf bounds the records that may still be queued; before it would exceed
 * DFIFO_CAP, a REGSEQ WAIT (dau_level <= 127) is sent and its reply awaited, after which
 * at most 127 are queued. Only frame f-1 can still have records queued when frame f
 * sends (frame f-2's flip is done, and a FLIP completes only after its DAU ops). */
#define DFIFO_CAP 448
static int dau_unconf, dau_tail[3];
static uint64_t n_credit_waits;
static void dau_credit(void)
{
	tl(TL_CREDIT, frame_no, 0, (uint32_t)dau_unconf, 0, 0);
	rs_step(RS_WAIT, CSR_NETDISP_DAU_LEVEL, 0, ~127u);
	rs_sync();
	tl(TL_CREDIT, frame_no, 1, 0, 0, 0);
	dau_unconf = 127;
	n_credit_waits++;
}

static unsigned drec_send(uint16_t fid, unsigned seq)
{
	unsigned np0 = 0;
	check_reply_counts();
	dau_unconf = done_frame >= (int)frame_no - 1 ? 0 : dau_tail[(frame_no + 2) % 3];
	for (int i = 0; i < ndrec; i += DREC_PER_PKT) {
		int n = ndrec - i < DREC_PER_PKT ? ndrec - i : DREC_PER_PKT;
		if (dau_unconf + n > DFIFO_CAP)
			dau_credit();
		dau_unconf += n;
		uint8_t pkt[16 + DREC_PER_PKT * 20];
		struct hdr h = { MAGIC, 1, OP_DAU, fid, (uint16_t)(seq + np0++), 0, 0, (uint16_t)n, 0, 0 };
		memcpy(pkt, &h, 16);
		memcpy(pkt + 16, &drecs[i], n * 20);
		xsend(pkt, 16 + n * 20);
		if (drec_log)
			for (int j = 0; j < n; j++) {
				uint32_t f = fid;
				fwrite(&f, 4, 1, drec_log);
				fwrite(&drecs[i + j], 20, 1, drec_log);
			}
		bytes_cmd += 16 + n * 20;
		bytes_sent += 16 + n * 20;
	}
	if (drec_log) fflush(drec_log);
	dau_tail[frame_no % 3] = dau_unconf;
	n_drec += ndrec;
	if (ndrec > drec_max) drec_max = ndrec;
	ndrec = 0;
	return np0;
}

/* a minus the live rects of P (x2 < x1 = dead) -> out[]; -1 if more than cap pieces */
#define FRAGCAP 32
static int rect_subtract(const lv_area_t *a, const lv_area_t *P, int np, lv_area_t *out)
{
	lv_area_t buf[2][FRAGCAP];
	int n = 1, cur = 0;
	buf[0][0] = *a;
	for (int k = 0; k < np && n; k++) {
		const lv_area_t *p = &P[k];
		if (p->x2 < p->x1) continue;
		lv_area_t *in = buf[cur], *o = buf[cur ^ 1];
		int m = 0;
		for (int i = 0; i < n; i++) {
			const lv_area_t *c = &in[i];
			if (c->x2 < p->x1 || c->x1 > p->x2 || c->y2 < p->y1 || c->y1 > p->y2) {
				if (m == FRAGCAP) return -1;
				o[m++] = *c;
				continue;
			}
			int my1 = c->y1 > p->y1 ? c->y1 : p->y1, my2 = c->y2 < p->y2 ? c->y2 : p->y2;
			lv_area_t pc[4];
			int npc = 0;
			if (c->y1 < p->y1) pc[npc++] = (lv_area_t){ c->x1, c->y1, c->x2, p->y1 - 1 };
			if (c->y2 > p->y2) pc[npc++] = (lv_area_t){ c->x1, p->y2 + 1, c->x2, c->y2 };
			if (c->x1 < p->x1) pc[npc++] = (lv_area_t){ c->x1, my1, p->x1 - 1, my2 };
			if (c->x2 > p->x2) pc[npc++] = (lv_area_t){ p->x2 + 1, my1, c->x2, my2 };
			if (m + npc > FRAGCAP) return -1;
			for (int j = 0; j < npc; j++) o[m++] = pc[j];
		}
		n = m;
		cur ^= 1;
	}
	memcpy(out, buf[cur], n * sizeof *out);
	return n;
}

/* DAU candidates of this frame, in DAU order (sync copies first, then fills) */
/* (sx0, sy0): source position of a.x1/a.y1 (COPY: pixels, FILL_MASK: bytes in the heap) */
struct cand { uint8_t kind, opa, sbuf, dead; uint32_t color; lv_area_t a; uint16_t sx0, sy0; };
static struct cand cands[MAXT + 2 * MAXR];
static int ncand;

/* Plan the frame: clip every candidate against the patch set P (pr[0..*np), may grow:
 * a candidate that fragments too much becomes a patch itself, then re-plan). Leaves the
 * records in drecs[]; returns 0, or -1 if planning gave up (caller sends the full frame). */
static int compact_plan(int buf, lv_area_t *pr, int *np, int npmax)
{
	for (int pass = 0; pass < 16; pass++) {
		int bad = -1;
		ndrec = 0;
		for (int i = 0; i < ncand && bad < 0; i++) {
			struct cand *c = &cands[i];
			if (c->dead) continue;
			lv_area_t fr[FRAGCAP];
			int nf = rect_subtract(&c->a, pr, *np, fr);
			if (nf < 0 || ndrec + nf > MAXDREC) { bad = i; break; }
			for (int j = 0; j < nf; j++)
				drec_add(c->kind, buf, &fr[j], c->sbuf,
					 c->sx0 + (fr[j].x1 - c->a.x1), c->sy0 + (fr[j].y1 - c->a.y1),
					 c->color, c->opa);
		}
		if (bad < 0) return 0;
		if (*np >= npmax) break;
		cands[bad].dead = 1;                 /* send its pixels instead */
		pr[(*np)++] = cands[bad].a;
		n_conv++;
		n_replan++;
	}
	ndrec = 0;
	return -1;
}

/* merge a list of rects: drop rects contained in others; returns covered area */
static uint64_t merge_rects(lv_area_t *r, int n)
{
	uint64_t area = 0;
	for (int i = 0; i < n; i++) {
		int dup = 0;
		for (int j = 0; j < n && !dup; j++)
			if (j != i && r[j].x2 >= r[j].x1 && rect_in(&r[i], &r[j]) && (!rect_in(&r[j], &r[i]) || j < i))
				dup = 1;
		if (dup) { r[i].x2 = r[i].x1 - 1; continue; }
		area += lv_area_get_size(&r[i]);
	}
	return area;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
	(void)px_map;
	add_rect(&hist[0], area);
	if (!lv_display_flush_is_last(disp)) {
		lv_display_flush_ready(disp);
		return;
	}
	tl(TL_FLUSH, frame_no, (uint32_t)sched_getcpu(), tl_khz(0), tl_khz(1), 0);
	check_reply_counts();
	if (frame_no >= 2)
		wait_flip_done((int)frame_no - 2);      /* flip of frame f-2 done */
	tl(TL_WAITED, frame_no, (uint32_t)done_frame, 0, 0, 0);
	static uint64_t tl_drec0, tl_bytes0;
	int buf = frame_no % 3;
	uint16_t fid = frame_no % 65535 + 1;
	unsigned seq = 0;
	int full = full_left > 0 || hist[0].full || hist[1].full || hist[2].full;
	if (full) {
		lv_area_t all = { 0, 0, W - 1, H - 1 };
		seq += send_rect(&all, fid, buf, seq);
		if (full_left) full_left--;
		ntrec = 0; trec_overflow = 0; frame_glyph_cyc = 0;
		/* a lost packet may have been a glyph upload: rebuild the atlas. Safe here: these
		 * full frames carry no DAU ops, and the next frame that uploads again waits (flip
		 * f-2) until the last frame that read the old atlas has completed. */
		if (short_frames != atlas_short_seen) {
			atlas_short_seen = short_frames;
			if (nshelf) atlas_reset();
		}
	} else if (mode == MODE_PIX3) {
		/* Merge the three frames' rectangles: drop duplicates / rectangles contained in
		 * another, and if what is left covers most of the screen, send it once whole
		 * (full-screen scenes would otherwise go out three times). */
		lv_area_t all_r[3 * MAXR];
		int n = 0;
		for (int k = 0; k < 3; k++)
			for (int i = 0; i < hist[k].n; i++)
				all_r[n++] = hist[k].a[i];
		uint64_t area = merge_rects(all_r, n);
		if (area > (uint64_t)W * H * 6 / 10) {
			lv_area_t full_a = { 0, 0, W - 1, H - 1 };
			seq += send_rect(&full_a, fid, buf, seq);
		} else {
			for (int i = 0; i < n; i++)
				if (all_r[i].x2 >= all_r[i].x1)
					seq += send_rect(&all_r[i], fid, buf, seq);
		}
		bytes_patch = bytes_sent - bytes_cmd;
	} else {
		/* 1) sync: the target buffer is 3 frames old; copy the previous 2 frames' dirty rects
		 *    from the newest complete buffer ((f-1)%3) on the FPGA, no pixels on the wire */
		int prev = (frame_no + 2) % 3;
		lv_area_t sr[2 * MAXR];
		int n = 0;
		for (int k = 1; k < 3; k++)
			for (int i = 0; i < hist[k].n; i++)
				sr[n++] = hist[k].a[i];
		uint64_t sarea = merge_rects(sr, n);
		/* don't copy what this frame repaints anyway: drop sync rects that lie inside one
		 * of this frame's dirty rects (a full-screen redraw needs no sync at all) */
		for (int i = 0; i < n; i++)
			for (int k = 0; k < hist[0].n && sr[i].x2 >= sr[i].x1; k++)
				if (rect_in(&sr[i], &hist[0].a[k])) { sarea -= lv_area_get_size(&sr[i]); sr[i].x2 = sr[i].x1 - 1; }
		if (sarea > (uint64_t)W * H * 6 / 10) {
			sr[0] = (lv_area_t){ 0, 0, W - 1, H - 1 }; n = 1;
			for (int k = 0; k < hist[0].n; k++)
				if (rect_in(&sr[0], &hist[0].a[k])) n = 0;
		}
		ncand = 0;
		for (int i = 0; i < n; i++) {
			if (sr[i].x2 < sr[i].x1) continue;
			if (compact) {
				cands[ncand++] = (struct cand){ DAU_COPY, 255, (uint8_t)prev, 0, 0, sr[i], (uint16_t)sr[i].x1, (uint16_t)sr[i].y1 };
			} else {
				uint32_t off = (uint32_t)sr[i].y1 * STRIDE + (uint32_t)sr[i].x1 * 4;
				dau_op(DAU_COPY, FBADDR[buf] + off, FBADDR[prev] + off, lv_area_get_width(&sr[i]),
				       lv_area_get_height(&sr[i]), 0, 255);
			}
			n_copy_ops++;
		}
		/* 2) this frame */
		lv_area_t pr[MAXT + MAXR + 2 * MAXR];      /* patches (+ room for converted candidates) */
		int np = 0;
		if (mode >= MODE_FILLS && !trec_overflow) {
			if (mode == MODE_TEXT) {
				double gus = frame_glyph_cyc / 100.0;
				win_glyph_us_sum += gus;
				if (gus > win_glyph_us_max) win_glyph_us_max = gus;
				int fallback = glyph_budget_us > 0 && gus > glyph_budget_us;
				for (int i = 0; i < ntrec; i++) {
					struct trec *r = &trecs[i];
					if (r->kind == T_LABEL)
						r->kind = fallback ? T_UNSUP : T_SKIP;   /* label area as one patch */
					else if (fallback && r->lab)
						r->kind = T_SKIP;                        /* covered by that patch */
				}
				if (fallback) text_skip = TEXT_SKIP + 1;
			}
			if (mode == MODE_TEXT) {
				/* atlas slots for this frame's glyphs; if the atlas is full, wait until no
				 * queued DAU op can read it (flip f-1 done => all earlier ops done), start
				 * over, and draw whatever still does not fit as pixels */
				for (int pass = 0; pass < 2; pass++) {
					int fail = 0;
					for (int i = 0; i < ntrec; i++)
						if (trecs[i].kind == T_GLYPH && glyphs[trecs[i].gi].ax < 0 &&
						    atlas_place(trecs[i].gi) < 0) {
							if (pass == 0) { fail = 1; break; }
							trecs[i].kind = T_UNSUP; n_glyph_unsup++;
						}
					if (!fail) break;
					wait_flip_done((int)frame_no - 1);
					atlas_reset();
				}
				for (int i = 0; i < nshelf; i++) {
					struct shelf *sh = &shelves[i];
					if (sh->dx0 < sh->dx1)
						seq += send_heap_rows(atlas, sh->y, sh->h, sh->dx0, sh->dx1, fid, seq);
					sh->dx0 = sh->dx1 = 0;
				}
			}
			for (int i = 0; i < ntrec; i++) {
				struct trec *r = &trecs[i];
				if (r->kind == T_SKIP || r->kind == T_LABEL) {
					continue;
				} else if (r->kind == T_GLYPH) {
					struct glyph *g = &glyphs[r->gi];
					cands[ncand++] = (struct cand){ DAU_FILL_MASK, r->opa, 3, 0, r->color, r->a,
									(uint16_t)(g->ax + r->ox), (uint16_t)(g->ay + r->oy) };
					n_glyph_ops++;
				} else if (r->kind == T_FILL) {
					int k = r->opa == 255 ? DAU_FILL : DAU_FILL_OPA;
					if (compact) {
						cands[ncand++] = (struct cand){ (uint8_t)k, r->opa, 0, 0, r->color, r->a, 0, 0 };
					} else {
						uint32_t off = (uint32_t)r->a.y1 * STRIDE + (uint32_t)r->a.x1 * 4;
						dau_op(k, FBADDR[buf] + off, 0, lv_area_get_width(&r->a),
						       lv_area_get_height(&r->a), r->color, r->opa);
					}
					n_fill_ops++;
				} else {
					pr[np++] = r->a;
					n_unsup++;
				}
			}
		} else {
			for (int i = 0; i < hist[0].n; i++)
				pr[np++] = hist[0].a[i];
		}
		uint64_t parea;
		if (compact) {
			/* clip the DAU ops against the patches: no fence, any arrival order is fine */
			uint64_t tp0 = now_ns();
			parea = merge_rects(pr, np);
			int plan_bad = parea > (uint64_t)W * H * 6 / 10 ||
				       compact_plan(buf, pr, &np, (int)(sizeof pr / sizeof pr[0])) < 0;
			plan_ns += now_ns() - tp0;
			if (plan_bad) {
				pr[0] = (lv_area_t){ 0, 0, W - 1, H - 1 }; np = 1;   /* whole frame as pixels */
				ndrec = 0;
			}
			/* Records go out AFTER the patches (-C: before): a record packet can stall the
			 * receiver's parser while the DAU command FIFO is full, and patches queued
			 * behind it would overflow the receive buffer. Last, the DAU works through
			 * them while we render the next frame. Order is irrelevant for correctness. */
			if (drec_first) seq += drec_send(fid, seq);
			parea = merge_rects(pr, np);
		} else {
			dau_fence();                       /* copies + fills done before any patch */
			parea = merge_rects(pr, np);
		}
		uint64_t b0 = bytes_sent;
		if (parea > (uint64_t)W * H * 6 / 10) {
			lv_area_t full_a = { 0, 0, W - 1, H - 1 };
			seq += send_rect(&full_a, fid, buf, seq);
		} else {
			for (int i = 0; i < np; i++)
				if (pr[i].x2 >= pr[i].x1)
					seq += send_rect(&pr[i], fid, buf, seq);
		}
		flush_batch();
		bytes_patch += bytes_sent - b0;
		if (compact && !drec_first) seq += drec_send(fid, seq);
	}
	ntrec = 0; trec_overflow = 0; frame_glyph_cyc = 0;
	int tl_pixtext = mode == MODE_TEXT && text_skip;
	if (mode == MODE_TEXT && text_skip) { n_text_pix_frames++; text_skip--; }
	flush_batch();
	frame_pkts[fid] = seq;
	struct hdr fl = { MAGIC, 1, OP_FLIP, fid, (uint16_t)seq, 0, 0, (uint16_t)seq, buf, 0 };
	xsend(&fl, sizeof fl);
	tl(TL_SENT, frame_no, seq, (uint32_t)(full | tl_pixtext << 1), (uint32_t)(n_drec - tl_drec0),
	   (uint32_t)(bytes_sent - tl_bytes0));
	tl_drec0 = n_drec; tl_bytes0 = bytes_sent;
	frame_no++;
	hist[2] = hist[1]; hist[1] = hist[0]; hist[0].n = 0; hist[0].full = 0;
	lv_display_flush_ready(disp);
}

static void tl_render_start(lv_event_t *e) { (void)e; tl(TL_RENDER, frame_no, 0, 0, 0, 0); }

int main(int argc, char **argv)
{
	const char *demo = "benchmark", *host = "192.168.0.51", *touch = "/dev/input/event0";
	int port = 5000;
	const char *iface = "end1", *fpga_mac = "10:e2:d5:00:00:00";
	int qdisc_bypass = 0;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-h")) host = argv[++i];
		else if (!strcmp(argv[i], "-p")) port = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-8")) use8888 = 1;
		else if (!strcmp(argv[i], "-t")) touch = argv[++i];
		else if (!strcmp(argv[i], "-m")) {
			const char *m = argv[++i];
			mode = !strcmp(m, "pix") ? MODE_PIX : !strcmp(m, "fills") ? MODE_FILLS :
			       !strcmp(m, "text") ? MODE_TEXT : MODE_PIX3;
		}
		else if (!strcmp(argv[i], "-c")) compact = 1;
		else if (!strcmp(argv[i], "-G")) glyph_budget_us = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-C")) compact = drec_first = 1;
		else if (!strcmp(argv[i], "-R")) drec_log = fopen(argv[++i], "wb");
		else if (!strcmp(argv[i], "-E")) raw_mode = 1;
		else if (!strcmp(argv[i], "-I")) iface = argv[++i];
		else if (!strcmp(argv[i], "-M")) fpga_mac = argv[++i];
		else if (!strcmp(argv[i], "-Q")) qdisc_bypass = 1;
		else if (!strcmp(argv[i], "-T")) {
			tl_f = fopen(argv[++i], "wb");
			if (!tl_f) { perror(argv[i]); return 1; }
			setvbuf(tl_f, NULL, _IOFBF, 1 << 20);
		}
		else demo = argv[i];
	}
	int sb = 4 << 20;
	if (raw_mode) {
		/* raw EtherType: the kernel adds the 14-byte Ethernet header, nothing else */
		sock = socket(AF_PACKET, SOCK_DGRAM, htons(ETHERTYPE_NETDISP));
		if (sock < 0) { perror("socket(AF_PACKET) (needs root)"); return 1; }
		int one = 1;
		setsockopt(sock, SOL_PACKET, PACKET_IGNORE_OUTGOING, &one, sizeof one);  /* no own frames on recv */
		if (qdisc_bypass) setsockopt(sock, SOL_PACKET, PACKET_QDISC_BYPASS, &one, sizeof one);
		dst_ll = (struct sockaddr_ll){ .sll_family = AF_PACKET, .sll_protocol = htons(ETHERTYPE_NETDISP),
					       .sll_ifindex = (int)if_nametoindex(iface), .sll_halen = 6 };
		if (!dst_ll.sll_ifindex) { fprintf(stderr, "no interface %s\n", iface); return 1; }
		unsigned m[6];
		if (sscanf(fpga_mac, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) { fprintf(stderr, "bad MAC\n"); return 1; }
		for (int k = 0; k < 6; k++) dst_ll.sll_addr[k] = (uint8_t)m[k];
		struct sockaddr_ll me = { .sll_family = AF_PACKET, .sll_protocol = htons(ETHERTYPE_NETDISP),
					  .sll_ifindex = dst_ll.sll_ifindex };
		if (bind(sock, (struct sockaddr *)&me, sizeof me)) { perror("bind"); return 1; }
		max_data = 1500 - 16;
	} else {
		sock = socket(AF_INET, SOCK_DGRAM, 0);
		struct sockaddr_in dst = { .sin_family = AF_INET, .sin_port = htons(port) };
		inet_pton(AF_INET, host, &dst.sin_addr);
		if (connect(sock, (struct sockaddr *)&dst, sizeof dst)) { perror("connect"); return 1; }
	}
	setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);

	lv_init();
	lv_tick_set_cb(tick_ms);
	lv_display_t *disp = lv_display_create(W, H);
	lv_display_set_color_format(disp, LV_COLOR_FORMAT_XRGB8888);
	lv_display_set_buffers(disp, fb, NULL, sizeof fb, LV_DISPLAY_RENDER_MODE_DIRECT);
	lv_display_set_flush_cb(disp, flush_cb);
	if (tl_f) {
		lv_display_add_event_cb(disp, tl_render_start, LV_EVENT_RENDER_START, NULL);
		tl_freq_fd[0] = open("/sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq", O_RDONLY);
		tl_freq_fd[1] = open("/sys/devices/system/cpu/cpufreq/policy4/scaling_cur_freq", O_RDONLY);
	}
	if (mode == MODE_TEXT) compact = 1;           /* glyph ops exist only as op-6 records */
	memset(ghead, -1, sizeof ghead);
	if (mode >= MODE_FILLS) {
		lv_draw_unit_t *obs = lv_draw_create_unit(sizeof(lv_draw_unit_t));
		obs->name = "netdau-observer";
		obs->evaluate_cb = obs_evaluate;
		obs->dispatch_cb = obs_dispatch;
	}

	/* Panel touch: the RTD2513A board's USB HID touchscreen, plugged into the RV2
	 * (single touch, ABS_X/Y 0..4095 + BTN_TOUCH). lv_evdev reads the axis ranges and
	 * scales them to the display. */
	if (strcmp(touch, "none")) {
		lv_indev_t *ts = lv_evdev_create(LV_INDEV_TYPE_POINTER, touch);
		printf("lvnd: touch %s %s\n", touch, ts ? "ok" : "NOT AVAILABLE");
	}

	printf("lvnd: LVGL %d.%d.%d, %s, %d draw threads, %s, sending %s to %s:%d\n",
	       LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH, demo, LV_DRAW_SW_DRAW_UNIT_CNT,
#ifdef NO_RVV
	       "plain C blends",
#else
	       "RVV blends",
#endif
	       use8888 ? "XRGB8888" : "RGB565", raw_mode ? "raw EtherType 0x88b5 via" : host,
	       raw_mode ? (int)dst_ll.sll_ifindex : port);
	if (mode == MODE_TEXT)
		printf("lvnd: text mode, glyph budget %d us/frame (predicted DAU time), %d skip frames after a fallback\n",
		       glyph_budget_us, TEXT_SKIP);
	fflush(stdout);

	tl(TL_START, 0, 0, 0, 0, 0);                  /* benchmark scene 0 starts now */
	if (!strcmp(demo, "widgets")) lv_demo_widgets();
	else if (!strcmp(demo, "music")) lv_demo_music();
	else lv_demo_benchmark();

	uint32_t t_report = tick_ms();
	unsigned f_last = 0;
	uint64_t b_last = 0;
	signal(SIGUSR1, on_usr1);
	signal(SIGUSR2, on_usr2);
	signal(SIGTERM, on_term);
	signal(SIGINT, on_term);
	for (;;) {
		if (term_req) {
			if (tl_f) fclose(tl_f);
			exit(0);
		}
		if (dump_req) {
			dump_req = 0;
			FILE *f = fopen("/tmp/lvnd_fb.raw", "wb");
			if (f) { fwrite(fb, sizeof fb, 1, f); fclose(f); }
		}
		if (paused) { usleep(10000); continue; }
		uint32_t d = lv_timer_handler();
		if (d > 5) d = 5;
		usleep(d * 1000);
		uint32_t t = tick_ms();
		if (t - t_report >= 5000) {
			printf("lvnd[%s]: %.1f frames/s sent, %.1f MB/s (cmd %.2f MB, patch %.2f MB total), "
			       "fill ops %llu, copy ops %llu, unsupported tasks %llu, fence wait %.1f ms total, %u short/lost frame replies (%u flip timeouts)"
			       "%s records %llu (max %d/frame), converted %llu, ctl send retries %llu\n",
			       mode == MODE_PIX3 ? "pix3" : mode == MODE_PIX ? "pix" : mode == MODE_FILLS ? "fills" : "text",
			       (frame_no - f_last) * 1000.0 / (t - t_report), (bytes_sent - b_last) / 1e3 / (t - t_report),
			       bytes_cmd / 1e6, bytes_patch / 1e6, (unsigned long long)n_fill_ops,
			       (unsigned long long)n_copy_ops, (unsigned long long)n_unsup, fence_us / 1e3, short_frames, flip_timeouts,
			       compact ? ", compact:" : ", regseq:", (unsigned long long)n_drec, drec_max, (unsigned long long)n_conv, xsend_retries);
			if (raw_mode) {
				/* replies the kernel dropped at our socket (rcvbuf full); PACKET_STATISTICS
				 * resets on read, so accumulate */
				struct tpacket_stats ps; socklen_t pl = sizeof ps;
				if (!getsockopt(sock, SOL_PACKET, PACKET_STATISTICS, &ps, &pl)) {
					sock_rx_pkts += ps.tp_packets; sock_rx_drops += ps.tp_drops;
				}
				printf("lvnd: socket rx %llu packets, %llu dropped by the kernel\n",
				       (unsigned long long)sock_rx_pkts, (unsigned long long)sock_rx_drops);
			}
			if (mode == MODE_TEXT)
				printf("lvnd[text]: glyph ops %llu, glyphs as pixels %llu, atlas %d glyphs in %d rows (%d shelves), "
				       "uploads %.1f kB, atlas resets %llu, credit waits %llu, label walk %.2f ms/frame, plan %.2f ms/frame, glyph DAU est avg %.0f max %.0f us/frame, text-as-pixels frames %llu\n",
				       (unsigned long long)n_glyph_ops,
				       (unsigned long long)n_glyph_unsup, nglyph, shelf_y, nshelf, bytes_upload / 1e3,
				       (unsigned long long)n_atlas_reset, (unsigned long long)n_credit_waits,
				       frame_no > f_last ? (iter_ns - iter_ns_last) / 1e6 / (frame_no - f_last) : 0.0,
				       frame_no > f_last ? (plan_ns - plan_ns_last) / 1e6 / (frame_no - f_last) : 0.0,
				       frame_no > f_last ? win_glyph_us_sum / (frame_no - f_last) : 0.0, win_glyph_us_max,
				       (unsigned long long)n_text_pix_frames);
			win_glyph_us_sum = win_glyph_us_max = 0;
			iter_ns_last = iter_ns; plan_ns_last = plan_ns;
			fflush(stdout);
			if (tl_f) fflush(tl_f);
			f_last = frame_no; b_last = bytes_sent; t_report = t;
		}
	}
}
