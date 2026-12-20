// Standalone soak for the Wukong MCU-level SoC (vexii_mcu): runs from DDR3 with
// no host attached and keeps running totals in a results block at the bottom
// of SRAM (0x10000000), readable over Etherbone at any time or printed with 's'
// on the console. One line per iteration on the UART as well.
//
// Per iteration:
//   - DDR3: write + verify a fresh xorshift sequence over 0x40100000..end
//     (255 MB; the firmware itself lives in the first 1 MB), inverted on odd
//     iterations so every bit sees both polarities.
//   - ROM: crc32 of the whole 128 KB ROM == value from iteration 1.
//   - SD: read sectors 0..7 (DMA into DDR3) -> crc == iteration 1, MBR 55aa.
//     sdcard_init runs ONCE (re-init after a read shifts the next read by 8
//     bytes: LiteX leaves the block2mem DMA enabled).
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <irq.h>
#include <libbase/uart.h>
#include <libbase/console.h>
#include <libbase/crc.h>
#include <liblitesdcard/sdcard.h>
#include <generated/csr.h>
#include <generated/mem.h>

#define MAGIC 0x50414b31u /* "SOAK1" */

struct results {
	uint32_t magic;
	uint32_t iter;          /* completed iterations */
	uint32_t seconds;       /* uptime of the soak */
	uint32_t mem_bad_words; /* total mismatching words */
	uint32_t mem_bad_iters;
	uint32_t crc_fail;
	uint32_t sd_fail;
	uint32_t sd_init_ok;
	uint32_t first_err_addr, first_err_exp, first_err_got, first_err_iter;
	uint32_t last_err_iter;
	uint32_t rom_crc, sd_crc;
	uint32_t phase;         /* 1 mem write, 2 mem verify, 3 rom, 4 sd, 5 idle */
};

#define R ((volatile struct results *)SRAM_BASE)

#define TEST_BASE (MAIN_RAM_BASE + 0x00100000)
#define TEST_END  (MAIN_RAM_BASE + MAIN_RAM_SIZE)

static uint8_t sdbuf[8 * 512] __attribute__((aligned(64)));

static void tick(void)
{
	if (timer0_ev_pending_read() & 1) {
		timer0_ev_pending_write(1);
		R->seconds++;
	}
}

static void summary(void)
{
	printf("\n== soak: iter %lu, %lu s | mem bad words %lu in %lu iters | crc fail %lu | sd fail %lu (init %s)\n",
	       (unsigned long)R->iter, (unsigned long)R->seconds,
	       (unsigned long)R->mem_bad_words, (unsigned long)R->mem_bad_iters,
	       (unsigned long)R->crc_fail, (unsigned long)R->sd_fail,
	       R->sd_init_ok ? "ok" : "FAILED");
	if (R->mem_bad_words)
		printf("   first error iter %lu @%08lx exp %08lx got %08lx; last error iter %lu\n",
		       (unsigned long)R->first_err_iter, (unsigned long)R->first_err_addr,
		       (unsigned long)R->first_err_exp, (unsigned long)R->first_err_got,
		       (unsigned long)R->last_err_iter);
}

static void poll_console(void)
{
	if (readchar_nonblock()) {
		char c = getchar();
		if (c == 's' || c == 'S')
			summary();
	}
}

static uint32_t xs(uint32_t x)
{
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return x;
}

static uint32_t mem_pass(uint32_t seed, uint32_t inv)
{
	volatile uint32_t *p;
	uint32_t x, bad = 0;

	R->phase = 1;
	x = seed;
	for (p = (volatile uint32_t *)TEST_BASE; p < (volatile uint32_t *)TEST_END; p++) {
		x = xs(x);
		*p = x ^ inv;
		if (((uintptr_t)p & 0x3ffff) == 0)
			tick();
	}
	R->phase = 2;
	x = seed;
	for (p = (volatile uint32_t *)TEST_BASE; p < (volatile uint32_t *)TEST_END; p++) {
		uint32_t got, exp;
		x = xs(x);
		exp = x ^ inv;
		got = *p;
		if (got != exp) {
			if (R->mem_bad_words == 0) {
				R->first_err_addr = (uint32_t)(uintptr_t)p;
				R->first_err_exp  = exp;
				R->first_err_got  = got;
				R->first_err_iter = R->iter + 1;
			}
			R->mem_bad_words++;
			bad++;
		}
		if (((uintptr_t)p & 0x3ffff) == 0)
			tick();
	}
	return bad;
}

int main(void)
{
	uint32_t seed = 0x2545f491;

	irq_setmask(0);
	irq_setie(1);
	uart_init();

	memset((void *)R, 0, sizeof(*R));
	R->magic = MAGIC;

	timer0_en_write(0);
	timer0_load_write(0);
	timer0_reload_write(CONFIG_CLOCK_FREQUENCY);
	timer0_en_write(1);
	timer0_ev_pending_write(1);

	printf("\nsoakfw: DDR3 %08lx-%08lx, ROM crc, SD sectors 0-7; results @%08lx; 's' = summary\n",
	       (unsigned long)TEST_BASE, (unsigned long)TEST_END, (unsigned long)SRAM_BASE);

	R->sd_init_ok = sdcard_init();
	printf("sdcard_init: %s\n", R->sd_init_ok ? "ok" : "FAILED");

	for (;;) {
		uint32_t bad, crc, sd = 0, inv = (R->iter & 1) ? 0xffffffffu : 0;

		seed = xs(seed + R->iter + 1);
		if (!seed)
			seed = 1;
		bad = mem_pass(seed, inv);
		if (bad) {
			R->mem_bad_iters++;
			R->last_err_iter = R->iter + 1;
		}

		R->phase = 3;
		crc = crc32((const unsigned char *)ROM_BASE, ROM_SIZE);
		if (R->iter == 0)
			R->rom_crc = crc;
		else if (crc != R->rom_crc)
			R->crc_fail++;

		R->phase = 4;
		if (R->sd_init_ok) {
			memset(sdbuf, 0xa5, sizeof(sdbuf));
			sdcard_read(0, 8, sdbuf);
			sd = crc32(sdbuf, sizeof(sdbuf));
			if (R->iter == 0)
				R->sd_crc = sd;
			if (sd != R->sd_crc || sdbuf[510] != 0x55 || sdbuf[511] != 0xaa)
				R->sd_fail++;
		}

		R->phase = 5;
		R->iter++;
		tick();
		printf("iter %lu %lus: mem %s (%lu) rom %08lx sd %08lx | totals bad %lu crcf %lu sdf %lu\n",
		       (unsigned long)R->iter, (unsigned long)R->seconds, bad ? "FAIL" : "ok",
		       (unsigned long)bad, (unsigned long)crc, (unsigned long)sd,
		       (unsigned long)R->mem_bad_words, (unsigned long)R->crc_fail,
		       (unsigned long)R->sd_fail);
		poll_console();
	}
	return 0;
}
