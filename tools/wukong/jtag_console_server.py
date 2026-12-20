#!/usr/bin/env python3
# Plain JTAG UART console: OpenOCD stream on BSCANE2 chain 2 -> TCP localhost:20002.
import os, sys, time
sys.path.insert(0, os.path.expanduser("~/opt/openxc7-build/tools"))
import jtag_stream_patch  # noqa: F401
from litex.build.openocd import OpenOCD
os.chdir("/tmp")
OpenOCD(os.path.expanduser("~/opt/openxc7-build/openocd_xc7_ch347.cfg")).stream(20002, 2)
