#!/usr/bin/env python3
# litex_term --jtag (JTAG UART console, BSCANE2 chain 2 on the Wukong builds) via
# this host's OpenOCD (see jtag_stream_patch.py). Run it in a real terminal:
#   litex_jtag_term.py --jtag-config ~/opt/openxc7-build/openocd_xc7_ch347.cfg --jtag-chain 2 jtag
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jtag_stream_patch  # noqa: F401
from litex.tools import litex_term
sys.exit(litex_term.main())
