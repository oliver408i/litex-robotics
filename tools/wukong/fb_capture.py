#!/usr/bin/env python3
"""Capture the buffer the scanout is showing (XRGB8888 1024x600) to a PNG, over Etherbone.

    fb_capture.py <csr.csv> out.png [--base 0x...]

Reads video_framebuffer_dma_base_active (the buffer on screen right now) unless --base is
given. With triple buffering the shown buffer is not written while it is on screen, so a
capture of it is a clean, complete frame (it can change between captures).
"""
import os, sys, struct
from litex.tools.remote.comm_udp import CommUDP
from PIL import Image
W, H = 1024, 600
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
c = CommUDP("192.168.0.51", 1234, timeout=float(os.environ.get("EB_TIMEOUT", "2"))); c.open()
base = int(sys.argv[sys.argv.index("--base") + 1], 0) if "--base" in sys.argv else c.read(csr["video_framebuffer_dma_base_active"])
words = []
for i in range(0, W * H, 255):
    words += c.read(base + 4 * i, min(255, W * H - i), burst="incr")
img = Image.frombytes("RGBX", (W, H), struct.pack(f"<{W*H}I", *words), "raw", "BGRX").convert("RGB")
img.save(sys.argv[2])
print(f"captured 0x{base:08x} -> {sys.argv[2]}")
