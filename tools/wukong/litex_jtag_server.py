#!/usr/bin/env python3
# litex_server --jtag via this host's OpenOCD (see jtag_stream_patch.py).
#   sleep inf | litex_jtag_server.py --jtag --jtag-config <cfg>   (stdin must stay open)
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jtag_stream_patch  # noqa: F401
from litex.tools import litex_server
sys.exit(litex_server.main())
