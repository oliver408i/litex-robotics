#!/usr/bin/env python3
# Compare the framebuffer contents in DDR3 with what the HDMI PHY actually received
# (wrapper fix #16 fb_probe CSRs: per-frame sum / rotate-xor hash / pixel count /
# underflow cycles of the active pixel stream at the PHY input).
#   fb_probe.py <csr.csv> [--frames N]
import sys, time
from litex.tools.remote.comm_udp import CommUDP

csr = {}
for line in open(sys.argv[1]):
    f = line.strip().split(",")
    if len(f) >= 3 and f[0] == "csr_register":
        csr[f[1]] = int(f[2], 0)
    if len(f) >= 3 and f[0] == "constant":
        csr["const_" + f[1].lower()] = f[2]
FB = int(csr.get("const_video_framebuffer_base", 0x40c00000))
W = int(csr.get("const_video_framebuffer_hres", 1024))
H = int(csr.get("const_video_framebuffer_vres", 600))
N = int(sys.argv[sys.argv.index("--frames") + 1]) if "--frames" in sys.argv else 8

c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
words = []
for i in range(0, W * H, 255):
    words += c.read(FB + 4 * i, min(255, W * H - i), burst="incr")
exp_sum, exp_hash = 0, 0
for v in words:
    v &= 0xffffff
    exp_sum = (exp_sum + v) & 0xffffffff
    exp_hash = (((exp_hash << 1) | (exp_hash >> 31)) & 0xffffffff) ^ v
print(f"expected: sum {exp_sum:08x} hash {exp_hash:08x} pixels {W*H}")

def rd(name):
    a = c.read(csr[f"fb_probe_{name}"]); b = c.read(csr[f"fb_probe_{name}"])
    return a if a == b else None

last = None
good = bad = 0
for _ in range(N):
    while True:
        fr = rd("frames")
        if fr is not None and fr != last:
            break
        time.sleep(0.003)
    last = fr
    s, h, p, u = rd("sum"), rd("hash"), rd("pixels"), rd("underflow")
    ok = (s == exp_sum and h == exp_hash and p == W * H)
    good += ok; bad += not ok
    print(f"frame {fr:8d}: sum {s:08x} hash {h:08x} pixels {p} underflow {u}  {'OK' if ok else 'MISMATCH'}"
          if None not in (s, h, p, u) else f"frame {fr}: unstable read")
print(f"{good} frames match, {bad} differ")
c.close()
