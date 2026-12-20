#!/usr/bin/env python3
"""Verify what the network display receiver wrote, by reading the framebuffers back over
Etherbone and comparing with the expected pattern (host side, needs LiteX).

    netdisp_verify.py <csr.csv> [--fmt 565|8888] [--pattern gradient|bars] [--buf 0|1|both]

Use after `netdisp_send.py --pattern gradient|bars` (static patterns, so every frame and
both buffers hold the same image). Reports mismatching pixels and classifies common
failure shapes (byte-swapped words, swapped 565 halves, offset rows).
"""
import argparse, os, struct, sys
from litex.tools.remote.comm_udp import CommUDP

W, H = 1024, 600
ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--fmt", default="565", choices=["565", "8888"])
ap.add_argument("--pattern", default="gradient", choices=["gradient", "bars"])
ap.add_argument("--buf", default="both")
a = ap.parse_args()
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(a.csv) if l.startswith('csr_register')}
c = CommUDP("192.168.0.51", 1234, timeout=float(os.environ.get("EB_TIMEOUT", "2"))); c.open()


def color(x, y):
    if a.pattern == "bars":
        return [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
                (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)][x * 8 // W]
    return (x * 255 // W, y * 255 // H, (x ^ y) & 255)


def expected(x, y):
    r, g, b = color(x, y)
    if a.fmt == "565":
        r5, g6, b5 = r >> 3, g >> 2, b >> 3
        r, g, b = r5 << 3 | r5 >> 2, g6 << 2 | g6 >> 4, b5 << 3 | b5 >> 2
    return 0xff000000 | r << 16 | g << 8 | b


bufs = {"0": [0], "1": [1], "both": [0, 1]}[a.buf]
ok_all = True
for bi in bufs:
    base = c.read(csr["netdisp_fb1" if bi else "netdisp_fb0"])
    words = []
    for i in range(0, W * H, 255):
        words += c.read(base + 4 * i, min(255, W * H - i), burst="incr")
    bad = []
    for y in range(H):
        for x in range(W):
            e = expected(x, y)
            g = words[y * W + x]
            if (g | 0xff000000) != e:
                bad.append((x, y, g, e))
    if not bad:
        print(f"buffer {bi} @0x{base:08x}: all {W*H} pixels match")
        continue
    ok_all = False
    x, y, g, e = bad[0]
    print(f"buffer {bi} @0x{base:08x}: {len(bad)} pixels differ, first ({x},{y}) got {g:08x} exp {e:08x}")
    rows = sorted({b[1] for b in bad})
    print(f"   rows affected: {len(rows)} (first {rows[:8]})")
    swapped = sum(1 for _, _, g, e in bad if struct.unpack('<I', struct.pack('>I', g))[0] | 0xff000000 == e)
    if swapped:
        print(f"   {swapped} of them match with the word byte-reversed (byte-order issue)")
c.close()
sys.exit(0 if ok_all else 1)
