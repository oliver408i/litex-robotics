#!/usr/bin/env python3
"""Colorlight i9 SoC for the SNN-MLP MNIST inference core, as a plain peripheral.

Port of targets/icepi_zero/mnist.py to the i9 (LFE5U-45F). Deliberately the
*core only* -- no LCD, no touch, no on-panel UI. That demo was already shown
working on the IcePi Zero (25F; docs/snn_mnist.md) and is not needed to
re-measure accuracy/latency/resource numbers for the sparsity paper
(paper/main.tex); porting it is separate, optional work. This top exists so
the hardware cross-check in that paper can be re-run on the 45F, at the same
N_MAC=2 the analysis assumes, which the original 25F run (captured at
N_MAC=1) does not match.

Same shape as targets/colorlight_i9/psc18sr.py: the CPU boots normally
(BaseSoC -- BIOS out of ROM, SDRAM, serial boot over the probe) and the SNN
core hangs off the side as an ordinary CSR + native-DMA-port peripheral. There
is no "boot role" ambiguity here the way there was for PSC18SR: the core never
touches the CPU's reset or holds any shared resource, so there is only one way
to wire it in.

add_snn_mlp() (gateware/soc_features.py) is already board-agnostic -- it only
touches soc.sdram.crossbar, soc.platform and an optional soc.platform.request
("user_led", ...) for busy/done indicators. The i9 platform only defines a
single active-low "user_led_n" pin (not the IcePi Zero's "user_led"), so the
LED wiring in add_snn_mlp silently no-ops here (caught by its own try/except);
status is read back over UART instead, same as the 25F standalone demo.

UNVERIFIED on this board as of writing:
  - The core has only closed timing at 50 MHz (IcePi Zero, LFE5U-25F). The
    i9's own README shows nextpnr failing STA at every frequency on every top
    and being wrong every time it was checked against hardware -- but that
    history is for bringup.py/psc18sr.py/lcd.py, not this core. Build at a
    conservative --sys-clk-freq (e.g. 50e6) first and confirm against the
    UART differential test (tools/stream_snn_mnist_uart.py) before trusting a
    higher default.
  - The weight blob format (tools/pack_snn_mnist_weights.py --n-mac 2) and the
    firmware (software/snn_mnist_demo/) are unchanged from the 25F build; they
    talk CSRs and SDRAM byte offsets, not board-specific addresses, so they
    should build and run unmodified against this target's generated headers,
    but this has not yet been exercised on real i9 hardware.

Build, load, and run the UART differential test (mirrors docs/snn_mnist.md's
end-to-end workflow, steps 4/6-8, substituting this top for
targets/icepi_zero/mnist.py and the probe for litex_term's serial boot):

    .venv/bin/python targets/colorlight_i9/mnist.py --build --load --sys-clk-freq 50e6
    PATH=/path/to/oss-cad-suite/bin:$PATH make -C software/snn_mnist_demo
    .venv/bin/python tools/pack_snn_mnist_weights.py --n-mac 2
    .venv/bin/python -m litex.tools.litex_term /dev/icelink-uart --speed 1000000 \
        --kernel software/snn_mnist_demo/snn_mnist_demo.bin
    .venv/bin/python tools/stream_snn_mnist_uart.py --port /dev/icelink-uart --n-images 100
"""
from base import BaseSoC, make_parser, run_build, add_eth_arguments, eth_kwargs

from gateware.soc_features import add_snn_mlp


class SNNMnistSoC(BaseSoC):
    def __init__(self, sys_clk_freq=90.625e6, sdram_rate="1:2", n_mac=2, eth=None, **kwargs):
        super().__init__(sys_clk_freq=sys_clk_freq, sdram_rate=sdram_rate, **kwargs)

        add_snn_mlp(self, n_mac=n_mac)

        # Etherbone defaults on, matching psc18sr.py -- this is a build meant
        # to end up in flash, and an image without it has no way back in but
        # the probe. Not required for the UART-only differential test above.
        if eth is not None and eth["with_etherbone"]:
            from gateware.soc_features import add_eth
            add_eth(self, **eth)


def main():
    parser = make_parser(description="Colorlight i9 SoC + SNN-MLP MNIST inference core "
                                     "(no LCD/touch -- UART-driven, see module docstring).")
    add_eth_arguments(parser)
    parser.add_target_argument("--n-mac", default=2, type=int,
                               help="Parallel MAC lanes in the core (default 2, the "
                                    "shipping 25F config). Must match the --n-mac given "
                                    "to tools/pack_snn_mnist_weights.py. N_MAC>2 needs "
                                    "loader/packer changes -- see docs/snn_mnist.md.")
    args = parser.parse_args()

    soc = SNNMnistSoC(
        sys_clk_freq = args.sys_clk_freq,
        sdram_rate   = "1:2" if args.sdram_half_rate else "1:1",
        n_mac        = args.n_mac,
        eth          = eth_kwargs(args),
        **parser.soc_argdict,
    )
    run_build(soc, args, parser)


if __name__ == "__main__":
    main()
