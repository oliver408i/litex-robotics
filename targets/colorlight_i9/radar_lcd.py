#!/usr/bin/env python3
"""Colorlight i9 SoC: ADC Doppler capture + on-board FFT + live spectrum on
the ST7796S LCD. No host needed: software/fft_bench measured a plain
fixed-point FFT on vexii-superscalar at 3.14ms for 1024 points (2026-10-09),
against a 51ms collection window, so no FFT gateware is needed.

The same samples also go out over UDP, so tools/adc_scope.py on a laptop
works alongside the panel. One MCP3008Sampler, two sinks: adc_stream.py's
ADCStreamer owns the pins and packetizes to UDP port 5005 (broadcast by
default -- plug the board straight into a laptop and it just arrives), and
gateware/adc_cpu.py taps that sampler's output as last/count CSRs for the
firmware. Channel, rate, enable and destination are the streamer's CSRs, so
tools/adc_stream_ctl.py (with --csr-csv build/radar_lcd/csr.csv) changes them
for both at once. The firmware's frequency axis assumes the build-time rate.

Standalone boot: the BIOS tries serial boot briefly, then boots firmware from
SPI flash at offset 0x700000 (FLASH_BOOT_ADDRESS) -- above the bitstream and
clear of the DOOM WAD at 0x200000..0x6002F4. Flash both halves:

    make -C software/radar_lcd BUILD_DIR=../../build/radar_lcd   # -> radar_lcd.fbi
    tools/i9_flash_bitstream.sh build/radar_lcd/gateware/colorlight_i5.bit
    tools/i9_flash_bitstream.sh software/radar_lcd/radar_lcd.fbi 0x700000

socboot.py --kernel still overrides it for development (serial boot wins).

With --no-etherbone there is no streamer; adc_cpu falls back to owning the
pins itself, and the display works the same.

    .venv/bin/python targets/colorlight_i9/radar_lcd.py --build --load --eth-phy 1

CPU is vexii-superscalar by default, same as lcd.py -- firmware does both the
FFT and the LCD drawing on one core, and lcd.py already established on
hardware that the bigger core is worth it here (docs/cpu_vexiiriscv.md). Needs
sbt+JDK21 on PATH if this SoC's memory-region shape doesn't match an
already-cached VexiiRiscv netlist (see bench-host-quirks memory / README).

Wiring: LCD/touch on P4 (same pins as lcd.py), MCP3008 on P3/pmodh (same pins
as adc_stream.py/adc.py) -- the same two headers used independently elsewhere
on this board, now on one image together.
"""
from base import BaseSoC, make_parser, run_build, add_eth_arguments, eth_kwargs

from gateware.soc_features import add_lcd_touch, add_eth, COLORLIGHT_I9_LCD_PINS
from gateware.adc_cpu import add_adc_cpu
from gateware.adc_stream import add_adc_stream


# Where radar_lcd.fbi lives in SPI flash; see the module docstring.
FIRMWARE_FLASH_OFFSET = 0x700000


class RadarLCDSoC(BaseSoC):
    def __init__(self, sys_clk_freq=87.5e6, sdram_rate="1:2", lcd_spi_clk_freq=185e6,
                 adc_sclk_freq=1e6, adc_sample_rate=20e3,
                 adc_dest_ip="255.255.255.255", adc_udp_port=5005, eth=None, **kwargs):
        super().__init__(
            sys_clk_freq   = sys_clk_freq,
            sdram_rate     = sdram_rate,
            spi_clk_freq   = lcd_spi_clk_freq,
            # add_lcd_touch requests these pins itself; BaseSoC must not park them.
            force_lcd_idle = False,
            **kwargs,
        )
        add_lcd_touch(self, lcd_spi_clk_freq, pins=COLORLIGHT_I9_LCD_PINS)
        sampler = None
        if eth is not None and eth["with_etherbone"]:
            add_eth(self, **eth)
            stream = add_adc_stream(self, sclk_freq=adc_sclk_freq, sample_rate=adc_sample_rate,
                                    dest_ip=adc_dest_ip, udp_port=adc_udp_port)
            sampler = stream.sampler
        add_adc_cpu(self, sclk_freq=adc_sclk_freq, sample_rate=adc_sample_rate,
                    sampler=sampler)
        self.add_constant("FLASH_BOOT_ADDRESS",
                          self.bus.regions["spiflash"].origin + FIRMWARE_FLASH_OFFSET)


def main():
    # vexii-superscalar, not the base default: this top is the ADC+LCD+FFT
    # combo, and the CPU carries all three jobs. `--cpu vexriscv` still gets
    # the small core back if sbt/JDK21 aren't on PATH.
    parser = make_parser(description="Colorlight i9 SoC: radar FFT + live spectrum on the LCD.",
                         default_cpu="vexii-superscalar")
    add_eth_arguments(parser)
    # sys stays at base.py's 87.5 MHz (SDRAM 175, half rate), NOT lcd.py's 90:
    # the ADC sample divisor is computed from the requested sys clock, and the
    # PLL turns a 90 MHz request into 90.625, which made the real sample rate
    # 20,139 sps against the firmware's 20,000 (velocity axis 0.7% low). 87.5
    # is exact. LCD: 185 MHz requested -> 183.3 from its own PLL -> SCK 91.7 MHz,
    # under the ~100 MHz panel wall (lcd.py docstring).
    parser.add_target_argument("--lcd-spi-clk-freq", default=185e6, type=float,
                               help="LCD engine SPI core clock (Hz). SCK = this / 2. "
                                    "Do not raise past ~200 MHz -- the ST7796S panel "
                                    "gives up around 100 MHz SCK before the FPGA does.")
    parser.add_target_argument("--adc-sclk-freq", default=1e6, type=float,
                               help="MCP3008 SCLK (Hz). Keep under ~1.8 MHz on a 3.3V part.")
    parser.add_target_argument("--adc-sample-rate", default=20e3, type=float,
                               help="ADC sample rate reset value (Hz), realised as an "
                                    "integer divisor of sys. Runtime-changeable over "
                                    "Etherbone with tools/adc_stream_ctl.py, but the LCD's "
                                    "frequency axis is fixed at this value.")
    parser.add_target_argument("--adc-dest-ip", default="255.255.255.255",
                               help="UDP stream destination. Broadcast by default, so a "
                                    "laptop on a direct cable receives it with no setup. "
                                    "Re-pointable at runtime: adc_stream_ctl.py --dest-ip/--auto.")
    parser.add_target_argument("--adc-udp-port", default=5005, type=lambda x: int(x, 0),
                               help="UDP stream destination port. Not 1234 (Etherbone).")
    args = parser.parse_args()

    soc = RadarLCDSoC(
        sys_clk_freq     = args.sys_clk_freq,
        sdram_rate       = "1:2" if args.sdram_half_rate else "1:1",
        lcd_spi_clk_freq = args.lcd_spi_clk_freq,
        adc_sclk_freq    = args.adc_sclk_freq,
        adc_sample_rate  = args.adc_sample_rate,
        adc_dest_ip      = args.adc_dest_ip,
        adc_udp_port     = args.adc_udp_port,
        eth              = eth_kwargs(args),
        **parser.soc_argdict,
    )
    run_build(soc, args, parser)


if __name__ == "__main__":
    main()
