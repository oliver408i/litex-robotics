#!/usr/bin/env python3
# Fill the whole framebuffer with one value, wait for the next frames, and compare
# the fb_probe sum with the expected value.   fb_fill_probe.py <csr.csv> 0xRRGGBB [...]
import sys, time
from litex.tools.remote.comm_udp import CommUDP
csr = {l.split(",")[1]: int(l.split(",")[2], 0) for l in open(sys.argv[1]) if l.startswith("csr_register")}
W, H, FB = 1024, 600, 0x40c00000
c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
def rd(n):
    while True:
        a, b = c.read(csr[f"fb_probe_{n}"]), c.read(csr[f"fb_probe_{n}"])
        if a == b: return a
for arg in sys.argv[2:]:
    v = int(arg, 0)
    blk = [v] * 255
    for i in range(0, W * H, 255):
        c.write(FB + 4 * i, blk[:min(255, W * H - i)]); time.sleep(4e-4)
    f0 = rd("frames")
    while rd("frames") < f0 + 3: time.sleep(0.005)
    s = rd("sum"); exp = (v & 0xffffff) * W * H & 0xffffffff
    per = s / (W * H)
    print(f"fill {v:06x}: probe sum {s:08x} expected {exp:08x}  {'OK' if s == exp else f'BAD (avg pixel {per:.3f} = 0x{int(round(per)):06x})'}")
c.close()
