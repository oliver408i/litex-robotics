/* Throughput benchmark for the Wukong network display receiver (gateware/netdisp.py).
 *
 *   gcc -O2 -o netdisp_bench netdisp_bench.c
 *   ./netdisp_bench [-h 192.168.0.51] [-p 5000] [-f 565|8888] [-n frames] [-b batch]
 *                   [-F] [-r rows] [-3] [-E [-I iface] [-M fpga-mac] [-Q]]
 *
 * Sends full 1024x600 frames (moving diagonal bands, precomputed) as row-run packets with
 * sendmmsg() in batches, then FLIP with the packet count, and waits for the FPGA's reply
 * (which arrives once the scanout shows the frame). Lost packets -> the frame is resent.
 *   -F   don't wait for the FLIP reply before sending the next frame's pixels (pipelined:
 *        measures raw link/receiver throughput; flips still happen, replies are drained)
 *   -r N send only the first N rows of each frame (partial-update workloads)
 *   -3   triple buffering: frame f -> buffer f%3; before drawing frame g only the flip of
 *        frame g-2 must be done (so the target buffer is not on screen). No resends;
 *        reports frames whose FLIP reply counted fewer packets than sent.
 *   -E   raw EtherType 0x88B5 (AF_PACKET on -I iface, default end1; needs root) instead of
 *        UDP: no IPv4/UDP headers, 1484 payload bytes per packet (UDP 1456); -Q bypasses
 *        the kernel qdisc. Reports CPU time per frame and real on-wire bytes (preamble,
 *        headers, FCS, inter-frame gap) for both transports.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/resource.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define W 1024
#define H 600
#define MAGIC 0x4644
enum { OP_565 = 1, OP_8888 = 2, OP_FLIP = 3, OP_STATUS = 4 };

struct __attribute__((packed)) hdr {
	uint16_t magic; uint8_t ver, op;
	uint16_t frame, seq, x, y, n; uint8_t buf, flags;
};
struct __attribute__((packed)) reply {
	uint16_t magic; uint8_t ver, op; uint16_t frame, got; uint32_t drops, rxp;
};

#define ETHERTYPE_NETDISP 0x88B5
static int raw_mode, sock_g;
static FILE *tlog;   /* -T: per-frame timeline */
static struct sockaddr_ll dst_ll;
static int xsend_retries;   /* control packets (FLIP/STATUS) the kernel refused at first */
static void xsend(const void *b, size_t n)
{
	for (;;) {
		ssize_t r = raw_mode ? sendto(sock_g, b, n, 0, (struct sockaddr *)&dst_ll, sizeof dst_ll)
				     : send(sock_g, b, n, 0);
		if (r >= 0 || (errno != ENOBUFS && errno != EAGAIN)) return;
		xsend_retries++;
	}
}
static double cpu_s(void)
{
	struct rusage u; getrusage(RUSAGE_SELF, &u);
	return u.ru_utime.tv_sec + u.ru_stime.tv_sec + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) * 1e-6;
}
/* bytes a packet with `payload` bytes after the transport header occupies on the wire:
 * preamble+SFD 8, Ethernet header 14, [IPv4 20 + UDP 8], payload padded to 46, FCS 4, IFG 12 */
static long wire_bytes(long payload)
{
	long l3 = raw_mode ? payload : payload + 28;
	return 8 + 14 + (l3 < 46 ? 46 : l3) + 4 + 12;
}

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

int main(int argc, char **argv)
{
	const char *iface = "end1", *fpga_mac = "10:e2:d5:00:00:00"; int qbypass = 0;
	const char *host = "192.168.0.51"; int port = 5000, fmt = 565, nframes = 60, batch = 64, pipelined = 0, rows = H, triple = 0;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-h")) host = argv[++i];
		else if (!strcmp(argv[i], "-p")) port = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-f")) fmt = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-n")) nframes = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-b")) batch = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-F")) pipelined = 1;
		else if (!strcmp(argv[i], "-r")) rows = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-3")) triple = 1;
		else if (!strcmp(argv[i], "-E")) raw_mode = 1;
		else if (!strcmp(argv[i], "-I")) iface = argv[++i];
		else if (!strcmp(argv[i], "-M")) fpga_mac = argv[++i];
		else if (!strcmp(argv[i], "-Q")) qbypass = 1;
		else if (!strcmp(argv[i], "-T")) tlog = fopen(argv[++i], "w");
	}
	int bpp = fmt == 565 ? 2 : 4, op = fmt == 565 ? OP_565 : OP_8888;
	int run = (raw_mode ? 1500 - 16 : 1472 - 16) / bpp;
	int per_row = (W + run - 1) / run, npk = rows * per_row;

	int s;
	if (raw_mode) {
		s = socket(AF_PACKET, SOCK_DGRAM, htons(ETHERTYPE_NETDISP));
		if (s < 0) { perror("socket(AF_PACKET) (needs root)"); return 1; }
		int one = 1;
		setsockopt(s, SOL_PACKET, PACKET_IGNORE_OUTGOING, &one, sizeof one);
		if (qbypass) setsockopt(s, SOL_PACKET, PACKET_QDISC_BYPASS, &one, sizeof one);
		dst_ll = (struct sockaddr_ll){ .sll_family = AF_PACKET, .sll_protocol = htons(ETHERTYPE_NETDISP),
					       .sll_ifindex = (int)if_nametoindex(iface), .sll_halen = 6 };
		unsigned m[6];
		if (!dst_ll.sll_ifindex || sscanf(fpga_mac, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
			fprintf(stderr, "bad -I/-M\n"); return 1; }
		for (int k = 0; k < 6; k++) dst_ll.sll_addr[k] = (uint8_t)m[k];
		struct sockaddr_ll me = { .sll_family = AF_PACKET, .sll_protocol = htons(ETHERTYPE_NETDISP),
					  .sll_ifindex = dst_ll.sll_ifindex };
		if (bind(s, (struct sockaddr *)&me, sizeof me)) { perror("bind"); return 1; }
	} else {
		s = socket(AF_INET, SOCK_DGRAM, 0);
		struct sockaddr_in dst = { .sin_family = AF_INET, .sin_port = htons(port) };
		inet_pton(AF_INET, host, &dst.sin_addr);
		connect(s, (struct sockaddr *)&dst, sizeof dst);
	}
	sock_g = s;
	int sb = 4 << 20; setsockopt(s, SOL_SOCKET, SO_SNDBUF, &sb, sizeof sb);
	struct timeval tv = { 0, 300000 }; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);

	/* 4 precomputed frame variants: packets = header + payload, contiguous */
	int pksz = sizeof(struct hdr) + run * bpp;
	uint8_t *frames[4];
	int *len = calloc(npk, sizeof(int));
	for (int v = 0; v < 4; v++) {
		frames[v] = malloc((size_t)npk * pksz);
		for (int y = 0, k = 0; y < rows; y++)
			for (int x0 = 0; x0 < W; x0 += run, k++) {
				int n = W - x0 < run ? W - x0 : run;
				uint8_t *p = frames[v] + (size_t)k * pksz;
				struct hdr h = { MAGIC, 1, op, 0, k, x0, y, n, 0, 0 };
				memcpy(p, &h, sizeof h);
				for (int i = 0; i < n; i++) {
					int x = x0 + i, b = ((x + y + 8 * v) / 32) & 7;
					int r = (b & 1) * 255, g = (b >> 1 & 1) * 255, bl = (b >> 2 & 1) * 255;
					if (bpp == 2) { uint16_t c = (r >> 3) << 11 | (g >> 2) << 5 | bl >> 3; memcpy(p + 16 + 2 * i, &c, 2); }
					else { uint32_t c = r << 16 | g << 8 | bl; memcpy(p + 16 + 4 * i, &c, 4); }
				}
				len[k] = 16 + n * bpp;
			}
	}

	struct mmsghdr *mm = calloc(batch, sizeof *mm);
	struct iovec *iov = calloc(batch, sizeof *iov);
	uint16_t fid = 0; long bytes = 0, wire = 0; int resends = 0, timeouts = 0; double wait = 0;
	double t0 = now(), c0 = cpu_s();
	int replies = 0, short_frames = 0;
	int done = -1, lost_replies = 0;   /* triple: newest frame index whose FLIP reply arrived */
	for (int f = 0; f < nframes; f++) {
		int buf = triple ? f % 3 : (f + 1) & 1; uint8_t *fr = frames[f & 3];
		if (triple) {
			double tw = now();
			/* flip of frame f-2 must be done. Matched by frame id: flips complete in
			 * order, so a reply for a later frame also covers a lost earlier reply.
			 * (Counting replies instead turned one lost reply into double buffering
			 * for the rest of the run: 48 -> 30 fps XRGB8888.) */
			while (done < f - 2) {
				struct reply rp;
				if (recv(s, &rp, sizeof rp, 0) < (ssize_t)sizeof rp) { timeouts++; done = f - 2; break; }
				if (rp.op != (0x80 | OP_FLIP)) continue;
				if (tlog) fprintf(tlog, "R %u %u %.6f\n", rp.frame, rp.got, now() - t0);
				int rf = (f - 1) - (int)((fid - rp.frame + 65535u) % 65535u);  /* fid = frame f-1's */
				if (rf <= done) continue;
				lost_replies += rf - done - 1;
				done = rf; replies++;
				if (rp.got != npk) short_frames++;
			}
			wait += now() - tw;
		}
		for (int attempt = 0; attempt < 3; attempt++) {
			fid = fid % 65535 + 1;
			double ts0 = now();
			for (int k = 0; k < npk; k += batch) {
				int m = npk - k < batch ? npk - k : batch;
				for (int j = 0; j < m; j++) {
					struct hdr *h = (struct hdr *)(fr + (size_t)(k + j) * pksz);
					h->frame = fid; h->buf = buf;
					iov[j].iov_base = h; iov[j].iov_len = len[k + j];
					mm[j].msg_hdr.msg_iov = &iov[j]; mm[j].msg_hdr.msg_iovlen = 1;
					mm[j].msg_hdr.msg_name = raw_mode ? &dst_ll : NULL;
					mm[j].msg_hdr.msg_namelen = raw_mode ? sizeof dst_ll : 0;
					bytes += len[k + j]; wire += wire_bytes(len[k + j]);
				}
				int sent = 0;
				while (sent < m) {
					int r = sendmmsg(s, mm + sent, m - sent, 0);
					if (r < 0) { if (errno == ENOBUFS || errno == EAGAIN) continue; perror("sendmmsg"); return 1; }
					sent += r;
				}
			}
			struct hdr fl = { MAGIC, 1, OP_FLIP, fid, npk, 0, 0, npk, buf, 0 };
			double ts1 = now();
			xsend(&fl, sizeof fl); wire += wire_bytes(sizeof fl);
			if (tlog) fprintf(tlog, "S %d %u %.6f %.6f %.6f\n", f, fid, ts0 - t0, ts1 - t0, now() - t0);
			if (pipelined || triple) break;
			double tw = now();
			struct reply rp;
			ssize_t r = recv(s, &rp, sizeof rp, 0);
			wait += now() - tw;
			if (r < (ssize_t)sizeof rp) { timeouts++; resends++; continue; }
			if (rp.got == npk) break;
			resends++;
		}
	}
	if (triple) {
		while (done < nframes - 1) {
			struct reply rp;
			if (recv(s, &rp, sizeof rp, 0) < (ssize_t)sizeof rp) { timeouts++; break; }
			if (rp.op != (0x80 | OP_FLIP)) continue;
			if (tlog) fprintf(tlog, "R %u %u %.6f\n", rp.frame, rp.got, now() - t0);
			int rf = (nframes - 1) - (int)((fid - rp.frame + 65535u) % 65535u);
			if (rf <= done) continue;
			lost_replies += rf - done - 1;
			done = rf; replies++;
			if (rp.got != npk) short_frames++;
		}
		lost_replies += nframes - 1 - done;
	}
	double dt = now() - t0, dc = cpu_s() - c0;
	/* drain replies / final status */
	struct reply rp; struct hdr st = { MAGIC, 1, OP_STATUS };
	tv.tv_usec = 50000; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	while (recv(s, &rp, sizeof rp, 0) > 0 && rp.op != (0x80 | OP_STATUS)) ;
	xsend(&st, sizeof st);
	tv.tv_usec = 300000; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	unsigned drops = 0, rxp = 0;
	for (int i = 0; i < 200; i++) {
		if (recv(s, &rp, sizeof rp, 0) <= 0) break;
		if (rp.op == (0x80 | OP_STATUS)) { drops = rp.drops; rxp = rp.rxp; break; }
	}
	printf("%s fmt %d rows %d %s: %d frames in %.2f s = %.1f fps, %.1f MB/s payload, %.1f MB/s on the wire "
	       "(%d px/packet, %d packets/frame), CPU %.2f ms/frame, "
	       "%d resends (%d timeouts), %d short frames, wait %.1f ms/frame; FPGA drops total %u, rx %u; lost replies %d, ctl send retries %d\n",
	       raw_mode ? (qbypass ? "raw+qbypass" : "raw") : "udp",
	       fmt, rows, triple ? "triple" : pipelined ? "pipelined" : "flip-synced", nframes, dt, nframes / dt,
	       bytes / dt / 1e6, wire / dt / 1e6, run, npk, dc * 1e3 / nframes, resends, timeouts, short_frames, wait * 1e3 / nframes, drops, rxp, lost_replies, xsend_retries);
	return 0;
}
