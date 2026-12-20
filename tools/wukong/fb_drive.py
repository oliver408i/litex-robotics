#!/usr/bin/env python3
# Drive builds/fbtest over Etherbone: send a command via ctrl_scratch, wait for
# the 0xD0000000|cmd reply, optionally verify the framebuffer against pattern A.
#   fb_drive.py <csr.csv> cmd N [--verify] [--secs S]
#   fb_drive.py <csr.csv> verify
#   fb_drive.py <csr.csv> mbox
import sys, time
from litex.tools.remote.comm_udp import CommUDP

csr = {}
for line in open(sys.argv[1]):
    f = line.strip().split(",")
    if len(f) >= 3 and f[0] == "csr_register":
        csr[f[1]] = int(f[2], 0)
    if len(f) >= 3 and f[0] == "constant":
        csr["const_" + f[1].lower()] = f[2]
SCRATCH = csr["ctrl_scratch"]
FB = int(csr.get("const_video_framebuffer_base", 0x40c00000))
W = int(csr.get("const_video_framebuffer_hres", 1024))
H = int(csr.get("const_video_framebuffer_vres", 600))
MBOX = FB - 0x1000
CLK = int(csr.get("const_config_clock_frequency", 100_000_000))

c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()

def pat_a(x, y):
    return (x * 255 // (W - 1)) << 16 | (y * 255 // (H - 1)) << 8 | ((x ^ y) & 0xff)

def read_words(addr, n, burst=255):
    out = []
    for i in range(0, n, burst):
        out += c.read(addr + 4 * i, min(burst, n - i), burst="incr")
    return out

def verify():
    t = time.time()
    fb = read_words(FB, W * H)
    bad = [i for i, v in enumerate(fb) if v != pat_a(i % W, i // W)]
    print(f"verify: {len(bad)} stale/wrong words of {W*H} ({time.time()-t:.1f} s read)")
    if bad:
        print(f"  first at y={bad[0]//W} x={bad[0]%W}, last at y={bad[-1]//W} x={bad[-1]%W}, "
              f"span {4*(bad[-1]-bad[0]+1)} B")
    return len(bad)

def cmd(n, secs=None):
    c.write(SCRATCH, n)
    if secs:
        time.sleep(secs)
        c.write(SCRATCH, 0)
    t = time.time()
    while time.time() - t < 30:
        v = c.read(SCRATCH)
        if v == (0xD0000000 | n) or (secs and v == 0):
            return True
        time.sleep(0.05)
    print(f"cmd {n}: no reply, scratch=0x{c.read(SCRATCH):08x}")
    return False

def mbox():
    m = read_words(MBOX, 5)
    print(f"mbox: magic=0x{m[0]:08x}")
    if m[1]:
        print(f"  full-frame CPU fill {m[1]/CLK*1e3:.1f} ms, clean {m[2]/CLK*1e3:.2f} ms")
    if m[3]:
        print(f"  animation {m[3]} frames in {m[4]/CLK:.2f} s = {m[3]/(m[4]/CLK):.0f} fps")

op = sys.argv[2]
if op == "cmd":
    n = int(sys.argv[3])
    secs = float(sys.argv[sys.argv.index("--secs") + 1]) if "--secs" in sys.argv else None
    print(f"cmd {n}:", "done" if cmd(n, secs) else "FAILED")
    if "--verify" in sys.argv:
        verify()
elif op == "verify":
    verify()
elif op == "mbox":
    mbox()
c.close()
