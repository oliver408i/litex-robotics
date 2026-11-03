/* lcd_off: turn the LCD fully off, then do nothing.
 *
 * Diagnostic for the radar's frame-rate noise (2026-11-02): with radar_lcd
 * running, the ADC stream carries ~17 counts rms at ~13.7 Hz (the firmware's
 * frame rate) and the backlight visibly twitches -- the 3V3 rail sagging with
 * each frame. Halting at the BIOS prompt dropped it to ~0.8 counts rms. This
 * firmware gives the same quiet baseline from a running program, so it can be
 * diffed against variants that add one load back at a time (backlight, panel
 * traffic, CPU/SDRAM work).
 *
 * The ADC UDP stream is gateware and keeps running throughout; watch it with
 * tools/adc_stream_rx.py --monitor.
 *
 * Panel off = backlight pin low, DISPOFF (0x28), SLPIN (0x10). The panel's
 * logic stays powered from the header's 3V3 -- this firmware cannot cut that.
 */
#include <stdint.h>

#include <irq.h>
#include <libbase/uart.h>
#include <system.h>
#include <generated/csr.h>
#include <generated/soc.h>

#include "lcd.h"
#include "log.h"

int main(void)
{
    uart_init();
#ifdef CONFIG_CPU_HAS_INTERRUPT
    /* uart_write() is IRQ-driven; without the ISR it blocks once the ring
     * buffer fills (see software/fft_bench). */
    irq_setie(1);
#endif
    log_puts("\nlcd_off: backlight off, display off, panel asleep; idling\n");

    lcd_hw_reset();              /* known state: reset pulse, backlight low */
    lcd_backlight(0);
    lcd_write_cmd(0x28);         /* DISPOFF */
    lcd_wait_idle();
    lcd_write_cmd(0x10);         /* SLPIN */
    lcd_wait_idle();
    busy_wait(120);              /* SLPIN needs 120 ms before anything else */

    log_puts("lcd_off: done\n");

    /* Do nothing. A plain spin keeps the CPU's draw constant -- no bursts,
     * which is the point. No SDRAM traffic: this loop lives in the I-cache. */
    for (;;)
        ;
    return 0;
}
