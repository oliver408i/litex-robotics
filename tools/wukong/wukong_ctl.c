/* wukong_ctl: control-plane access to the Wukong display controller over the network,
 * through NetDisplayRx's REGSEQ op (UDP 5000, gateware/netdisp.py) -- no Etherbone.
 *
 *   wukong_ctl [-h 192.168.0.51] ddc get <vcp>            DDC/CI Get VCP (e.g. 0x10 brightness)
 *   wukong_ctl [-h ...]          ddc set <vcp> <value>    DDC/CI Set VCP
 *   wukong_ctl [-h ...]          reg read <addr>
 *   wukong_ctl [-h ...]          reg write <addr> <value>
 *   -s [dev]   use the SPI control plane (gateware/spi_ctl.py, wrapper fix #22) instead of
 *              UDP: default /dev/spidev3.0, mode 0, 8 MHz (-S <hz> to change). Same steps,
 *              its own REGSEQ engine on the FPGA, so it never blocks the pixel path.
 *
 * DDC goes through the hardware I2C byte engine at 0x82000000 (wrapper fix #15b):
 *   +0 xfer  write: data[7:0] ack[8] read[9] write[10] start[11] stop[12]
 *            read:  data[7:0] ack[8] (slave ACKed last write) idle[13]
 *   +4 config: clock divider; SCL period = 2*(div+1) sys clocks (999 = 50 kHz at 100 MHz)
 * One REGSEQ packet per I2C transaction; the I2C byte waits happen in the FPGA, so
 * no network round trip sits inside an I2C transfer. Get VCP is two packets with the
 * host sleeping the 40 ms DDC/CI reply delay in between (the FPGA would otherwise stall
 * pixel traffic for that long).
 *
 * Build (on the PC):  riscv64-linux-gnu-gcc ... -O2 -o wukong_ctl wukong_ctl.c  (see Makefile notes
 * in builds/lvnd for the sysroot flags)
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <unistd.h>

#define MAGIC 0x4644
#define OP_REGSEQ 5
enum { RS_WRITE = 1, RS_READ = 2, RS_WAIT = 3, RS_DELAY = 4 };

#define DDC_XFER 0x82000000u
#define DDC_CFG  0x82000004u
#define DDC_DIV  999u                  /* 50 kHz SCL at 100 MHz sys */
#define X_ACK   (1u << 8)
#define X_READ  (1u << 9)
#define X_WRITE (1u << 10)
#define X_START (1u << 11)
#define X_STOP  (1u << 12)
#define X_IDLE  (1u << 13)

struct __attribute__((packed)) hdr {
	uint16_t magic; uint8_t ver, op;
	uint16_t frame, seq, x, y, n; uint8_t buf, flags;
};
struct step { uint32_t kind, addr, value, mask; };

static struct step seq[96];
static int nsteps;
static int sock;
static int spifd = -1;
static uint32_t spi_hz = 8000000;

static int spi_xfer(const uint8_t *tx, uint8_t *rx, int len)
{
	struct spi_ioc_transfer t = { .tx_buf = (unsigned long)tx, .rx_buf = (unsigned long)rx,
	                              .len = (uint32_t)len, .speed_hz = spi_hz, .bits_per_word = 8 };
	int r = ioctl(spifd, SPI_IOC_MESSAGE(1), &t);
	usleep(60);                            /* >= 20 us idle ends the frame (no chip select) */
	return r;
}

/* SPI transport: REGSEQ frame, then poll RESULT frames until not busy */
static int run_spi(uint32_t *out, int *status)
{
	static uint8_t tx[4 + sizeof seq], rx[4 + sizeof seq];
	tx[0] = 0xA5; tx[1] = (uint8_t)nsteps; tx[2] = tx[3] = 0;
	memcpy(tx + 4, seq, nsteps * sizeof(struct step));
	int len = 4 + nsteps * (int)sizeof(struct step);
	nsteps = 0;
	if (spi_xfer(tx, rx, len) < 0) { perror("spi"); return -1; }
	uint8_t q[1 + 8 + 4 * 32], r[sizeof q];
	memset(q, 0, sizeof q); q[0] = 0x5A;
	for (int tries = 0; tries < 2000; tries++) {
		if (spi_xfer(q, r, sizeof q) < 0) { perror("spi"); return -1; }
		uint32_t st, nr;
		memcpy(&st, r + 1, 4); memcpy(&nr, r + 5, 4);
		if (st >> 31) { usleep(200); continue; }      /* busy */
		*status = (int)(st & 0x7fff) | ((st >> 30 & 1) ? 0x8000 : 0);
		if (nr > 32) nr = 32;
		memcpy(out, r + 9, 4 * nr);
		return (int)nr;
	}
	fprintf(stderr, "SPI REGSEQ still busy\n");
	return -1;
}

static void st(uint32_t kind, uint32_t addr, uint32_t value, uint32_t mask)
{
	seq[nsteps++] = (struct step){ kind, addr, value, mask };
}
static void i2c_op(uint32_t xfer, int read_back)
{
	st(RS_WRITE, DDC_XFER, xfer, 0);
	st(RS_WAIT, DDC_XFER, X_IDLE, X_IDLE);
	if (read_back)
		st(RS_READ, DDC_XFER, 0, 0);
}
static void i2c_start(void)           { i2c_op(X_START, 0); }
static void i2c_stop(void)            { i2c_op(X_STOP, 0); }
static void i2c_write(uint8_t b)      { i2c_op(X_WRITE | b, 1); }      /* reads back ACK */
static void i2c_read(int ack)         { i2c_op(X_READ | (ack ? X_ACK : 0), 1); }

/* send the collected steps, return number of read values (into out[]), -1 on error */
static int run(uint32_t *out, int *status)
{
	if (spifd >= 0)
		return run_spi(out, status);
	static uint16_t frame = 1;
	uint8_t pkt[16 + sizeof seq];
	struct hdr h = { MAGIC, 1, OP_REGSEQ, frame++, 0, 0, 0, (uint16_t)nsteps, 0, 0 };
	memcpy(pkt, &h, 16);
	memcpy(pkt + 16, seq, nsteps * sizeof(struct step));
	send(sock, pkt, 16 + nsteps * sizeof(struct step), 0);
	nsteps = 0;
	for (;;) {
		struct pollfd pf = { sock, POLLIN, 0 };
		if (poll(&pf, 1, 1000) <= 0) { fprintf(stderr, "no REGSEQ reply\n"); return -1; }
		uint8_t r[16 + 4 * 32];
		ssize_t n = recv(sock, r, sizeof r, 0);
		if (n < 16 || r[3] != (0x80 | OP_REGSEQ) || *(uint16_t *)(r + 4) != h.frame)
			continue;                     /* not ours (e.g. a stale reply) */
		*status = *(uint16_t *)(r + 6);
		uint32_t nr = *(uint32_t *)(r + 8);
		if (nr > 32 || (ssize_t)(16 + 4 * nr) > n) nr = 0;
		memcpy(out, r + 16, 4 * nr);
		return (int)nr;
	}
}

static int ddc_set(int vcp, int value)
{
	uint8_t m[] = { 0x51, 0x84, 0x03, (uint8_t)vcp, (uint8_t)(value >> 8), (uint8_t)value };
	uint8_t chk = 0x6e;
	st(RS_WRITE, DDC_CFG, DDC_DIV, 0);
	i2c_start();
	i2c_write(0x6e);
	for (unsigned i = 0; i < sizeof m; i++) { i2c_write(m[i]); chk ^= m[i]; }
	i2c_write(chk);
	i2c_stop();
	uint32_t v[32]; int status;
	int n = run(v, &status);
	if (n < 0) return 1;
	int nack = 0;
	for (int i = 0; i < n; i++) if (!(v[i] & X_ACK)) nack++;
	printf("ddc set vcp 0x%02x = %d: %s (%d bytes, %d NACK%s)\n", vcp, value,
	       (status & 0x8000) ? "I2C TIMEOUT" : nack ? "NACKed" : "ok", n, nack, nack == 1 ? "" : "s");
	return (status & 0x8000) || nack;
}

static int ddc_get(int vcp)
{
	uint8_t m[] = { 0x51, 0x82, 0x01, (uint8_t)vcp };
	uint8_t chk = 0x6e;
	uint32_t v[32]; int status;
	/* request */
	st(RS_WRITE, DDC_CFG, DDC_DIV, 0);
	i2c_start();
	i2c_write(0x6e);
	for (unsigned i = 0; i < sizeof m; i++) { i2c_write(m[i]); chk ^= m[i]; }
	i2c_write(chk);
	i2c_stop();
	int n = run(v, &status);
	if (n < 0) return 1;
	int nack = 0;
	for (int i = 0; i < n; i++) if (!(v[i] & X_ACK)) nack++;
	if ((status & 0x8000) || nack) {
		printf("ddc get vcp 0x%02x: request %s\n", vcp, (status & 0x8000) ? "I2C TIMEOUT" : "NACKed");
		return 1;
	}
	usleep(50000);                         /* DDC/CI: host waits >= 40 ms before reading */
	/* reply: 0x6F, then 11 bytes */
	i2c_start();
	i2c_write(0x6f);
	for (int i = 0; i < 11; i++) i2c_read(i < 10);
	i2c_stop();
	n = run(v, &status);
	if (n < 12 || (status & 0x8000) || !(v[0] & X_ACK)) {
		printf("ddc get vcp 0x%02x: reply read failed (n=%d status 0x%x)\n", vcp, n, status);
		return 1;
	}
	uint8_t b[11];
	uint8_t x = 0x50;
	for (int i = 0; i < 11; i++) { b[i] = v[1 + i] & 0xff; if (i < 10) x ^= b[i]; }
	if (b[2] != 0x02 || b[4] != vcp || x != b[10]) {
		printf("ddc get vcp 0x%02x: bad reply", vcp);
		for (int i = 0; i < 11; i++) printf(" %02x", b[i]);
		printf("\n");
		return 1;
	}
	printf("ddc vcp 0x%02x: current %d, max %d%s\n", vcp, b[8] << 8 | b[9], b[6] << 8 | b[7],
	       b[3] ? " (display reports: unsupported VCP)" : "");
	return 0;
}

int main(int argc, char **argv)
{
	const char *host = "192.168.0.51";
	int a = 1;
	for (;;) {
		if (argc > a + 1 && !strcmp(argv[a], "-h")) { host = argv[a + 1]; a += 2; }
		else if (argc > a + 1 && !strcmp(argv[a], "-S")) { spi_hz = strtoul(argv[a + 1], 0, 0); a += 2; }
		else if (argc > a && !strcmp(argv[a], "-s")) {
			const char *dev = "/dev/spidev3.0";
			if (argc > a + 1 && argv[a + 1][0] == '/') { dev = argv[a + 1]; a++; }
			a++;
			spifd = open(dev, O_RDWR);
			if (spifd < 0) { perror(dev); return 1; }
			uint8_t mode = SPI_MODE_0, bits = 8;
			ioctl(spifd, SPI_IOC_WR_MODE, &mode);
			ioctl(spifd, SPI_IOC_WR_BITS_PER_WORD, &bits);
		} else break;
	}
	if (argc - a < 2) {
		fprintf(stderr, "usage: %s [-h host] ddc get <vcp> | ddc set <vcp> <value> | "
		        "reg read <addr> | reg write <addr> <value>\n", argv[0]);
		return 2;
	}
	sock = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in dst = { .sin_family = AF_INET, .sin_port = htons(5000) };
	inet_pton(AF_INET, host, &dst.sin_addr);
	connect(sock, (struct sockaddr *)&dst, sizeof dst);

	const char *what = argv[a], *verb = argv[a + 1];
	uint32_t v[32]; int status;
	if (!strcmp(what, "ddc") && !strcmp(verb, "get") && argc - a >= 3)
		return ddc_get((int)strtol(argv[a + 2], 0, 0));
	if (!strcmp(what, "ddc") && !strcmp(verb, "set") && argc - a >= 4)
		return ddc_set((int)strtol(argv[a + 2], 0, 0), (int)strtol(argv[a + 3], 0, 0));
	if (!strcmp(what, "reg") && !strcmp(verb, "read") && argc - a >= 3) {
		uint32_t addr = strtoul(argv[a + 2], 0, 0);
		st(RS_READ, addr, 0, 0);
		if (run(v, &status) != 1) return 1;
		printf("0x%08x = 0x%08x\n", addr, v[0]);
		return 0;
	}
	if (!strcmp(what, "reg") && !strcmp(verb, "write") && argc - a >= 4) {
		st(RS_WRITE, strtoul(argv[a + 2], 0, 0), strtoul(argv[a + 3], 0, 0), 0);
		if (run(v, &status) < 0) return 1;
		printf("ok\n");
		return 0;
	}
	fprintf(stderr, "bad arguments\n");
	return 2;
}
