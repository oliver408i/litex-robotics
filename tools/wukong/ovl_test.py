#!/usr/bin/env python3
"""Show a test pattern on the VideoOverlay layer (wrapper fix #18), host-only over Etherbone.

    ovl_test.py <csr.csv> [x y w h]     default 256x128 window at (384, 236)
    ovl_test.py <csr.csv> off

Pattern (ARGB8888, straight alpha): 8 vertical bands of increasing alpha (0 = invisible
.. 255 = opaque) over a red->blue horizontal gradient, with a 2-px opaque white border.
On screen: the left band shows nothing, the right band is solid colour, the border
frames the exact window.
"""
import struct, sys
from litex.tools.remote.comm_udp import CommUDP
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
if len(sys.argv) > 2 and sys.argv[2] == "off":
    c.write(csr["video_overlay_enable"], 0); print("overlay off"); sys.exit()
x, y, w, h = (map(int, sys.argv[2:6]) if len(sys.argv) >= 6 else (384, 236, 256, 128))
assert w % 4 == 0
BUF = 0x41400000
px = []
for j in range(h):
    for i in range(w):
        if i < 2 or j < 2 or i >= w - 2 or j >= h - 2:
            px.append(0xffffffff)
        else:
            a = min(255, (i * 8 // w) * 255 // 7)
            r = 255 - i * 255 // w; b = i * 255 // w; g = j * 255 // h
            px.append(a << 24 | r << 16 | g << 8 | b)
for i in range(0, len(px), 255):
    c.write(BUF + 4 * i, px[i:i + 255])
c.write(csr["video_overlay_enable"], 0)
c.write(csr["video_overlay_base"], BUF)
c.write(csr["video_overlay_pos"], y << 16 | x)
c.write(csr["video_overlay_size"], h << 16 | w)
c.write(csr["video_overlay_enable"], 1)
import time; time.sleep(0.1)
print(f"overlay {w}x{h} at ({x},{y}) from 0x{BUF:08x}; base_active 0x{c.read(csr['video_overlay_base_active']):08x}, "
      f"underflow last frame {c.read(csr['video_overlay_underflow'])}")
c.close()
