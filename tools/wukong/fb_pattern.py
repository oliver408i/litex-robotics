#!/usr/bin/env python3
# Draw a test pattern straight into the LiteX video framebuffer over Etherbone.
#   fb_pattern.py [--base 0x40c00000] [--w 1024] [--h 600]
# Layout (32-bit XRGB words):
#   top 40%    : 8 colour bars W Y C G M R B K   (checks channel order)
#   next 20%   : grey ramp left->right, then R / G / B ramps in thirds
#   bottom 40% : 1-px checkerboard (left half) | 8-px checkerboard (right half)
#   1-px white border around the whole frame (checks first/last pixel + line)
import argparse, struct, time
from litex.tools.remote.comm_udp import CommUDP

ap = argparse.ArgumentParser()
ap.add_argument("--base", type=lambda x: int(x, 0), default=0x40c00000)
ap.add_argument("--w", type=int, default=1024)
ap.add_argument("--h", type=int, default=600)
ap.add_argument("--ip", default="192.168.0.51")
ap.add_argument("--burst", type=int, default=255)
ap.add_argument("--pace", type=float, default=1e-3)
a = ap.parse_args()
W, H = a.w, a.h

def rgb(r, g, b): return (r << 16) | (g << 8) | b
bars = [rgb(255,255,255), rgb(255,255,0), rgb(0,255,255), rgb(0,255,0),
        rgb(255,0,255), rgb(255,0,0), rgb(0,0,255), rgb(0,0,0)]

def pixel(x, y):
    if x == 0 or y == 0 or x == W - 1 or y == H - 1:
        return rgb(255, 255, 255)
    if y < H * 4 // 10:
        return bars[x * 8 // W]
    if y < H * 5 // 10:
        v = x * 255 // (W - 1)
        return rgb(v, v, v)
    if y < H * 6 // 10:
        third, v = y * 3 // 1 // H, x * 255 // (W - 1)
        band = (y - H * 5 // 10) * 3 // (H // 10)
        return [rgb(v, 0, 0), rgb(0, v, 0), rgb(0, 0, v)][min(band, 2)]
    if x < W // 2:
        return rgb(255, 255, 255) if (x ^ y) & 1 else 0
    return rgb(255, 255, 255) if ((x >> 3) ^ (y >> 3)) & 1 else 0

words = [pixel(x, y) for y in range(H) for x in range(W)]
c = CommUDP(a.ip, 1234, timeout=0.5); c.open()
t = time.time()
for i in range(0, len(words), a.burst):
    c.write(a.base + 4 * i, words[i:i + a.burst])
    time.sleep(a.pace)
dt = time.time() - t
print(f"{len(words)*4/1e6:.2f} MB in {dt:.1f} s ({len(words)*4/dt/1e6:.2f} MB/s)")

# Spot-check: read back 8 random-ish lines and count mismatches.
bad = 0
for y in (0, 1, H // 5, H * 9 // 20, H // 2 + 5, H * 7 // 10, H - 2, H - 1):
    row = []
    for x0 in range(0, W, a.burst):
        n = min(a.burst, W - x0)
        row += c.read(a.base + 4 * (y * W + x0), n, burst="incr")
    bad += sum(1 for x in range(W) if row[x] != words[y * W + x])
print(f"readback: {bad} mismatching words in 8 lines")
c.close()
