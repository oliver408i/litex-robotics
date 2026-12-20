#!/usr/bin/env python3
"""DAU cost per op vs op size: N op-6 records of one kind/size into fb1, then read the
DAU busy-cycle counter (dau_cycles) and op counter (dau_ops) over Etherbone.
    dau_opcost.py <csr.csv> [N]"""
import struct, socket, sys, time
from litex.tools.remote.comm_udp import CommUDP
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
N = int(sys.argv[2]) if len(sys.argv) > 2 else 400
eb = CommUDP("192.168.0.51", 1234, timeout=3); eb.open()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(1.0)
DST = ("192.168.0.51", 5000)
fid = [200]
def hdr(op, x=0, y=0, n=0, buf=0, frame=0, seq=0):
    return struct.pack("<HBBHHHHHBB", 0x4644, 1, op, frame, seq, x, y, n, buf, 0)
def regseq(steps):
    fid[0] += 1
    s.sendto(hdr(5, n=len(steps), frame=fid[0]) + b"".join(steps), DST)
    while True:
        d, _ = s.recvfrom(256)
        if d[3] == 0x85 and struct.unpack("<H", d[4:6])[0] == fid[0]:
            return struct.unpack("<H", d[6:8])[0]
WAIT = lambda a, v, m: struct.pack("<4I", 3, a, v, m)
def drec(kind, dbuf, x, y, w, h, sbuf=0, sx=0, sy=0, color=0x80ff40, opa=255):
    return struct.pack("<5I", kind | dbuf << 8 | sbuf << 10 | opa << 16, x | y << 16, w | h << 16, sx | sy << 16, color)
def run(kind, w, h):
    recs = []
    x, y = 0, 20
    for i in range(N):
        if x + w > 1024: x = 0; y += h
        if y + h > 580: y = 20
        if kind == 3:   r = drec(3, 1, x, y, w, h, sbuf=3, sx=(i * 16) % 2048, sy=1500, opa=200)
        elif kind == 4: r = drec(4, 1, x, y, w, h, sbuf=2, sx=x, sy=y)
        elif kind == 5: r = drec(5, 1, x, y, w, h, sbuf=3, sx=(i * 16) % 512, sy=1600)
        else:           r = drec(kind, 1, x, y, w, h, opa=200)
        recs.append(r); x += w
    c0, o0 = eb.read(csr["dau_cycles"]), eb.read(csr["dau_ops"])
    t0 = time.time()
    for i in range(0, N, 72):
        chunk = recs[i:i + 72]
        s.sendto(hdr(6, n=len(chunk), frame=fid[0] + 1) + b"".join(chunk), DST)
    regseq([WAIT(csr["dau_status"], 0, 1)])
    t1 = time.time()
    c1, o1 = eb.read(csr["dau_cycles"]), eb.read(csr["dau_ops"])
    ops = (o1 - o0) & 0xffffffff; cyc = (c1 - c0) & 0xffffffff
    return ops, cyc
names = {1: "FILL", 2: "FILL_OPA", 3: "FILL_MASK", 4: "COPY", 5: "BLEND_ARGB"}
print(f"N={N} ops per point; cycles at 100 MHz")
print(f"{'kind':10s} {'w x h':>8s} {'ops':>5s} {'cyc/op':>8s} {'px/op':>6s} {'px/cyc':>7s} {'Mops/s':>7s}")
for kind in (1, 2, 3, 4):
    for w, h in ((1, 1), (4, 4), (8, 8), (12, 16), (16, 24), (32, 32), (64, 64), (256, 16), (1024, 4)):
        ops, cyc = run(kind, w, h)
        if ops != N: print("  ops mismatch", ops)
        print(f"{names[kind]:10s} {f'{w}x{h}':>8s} {ops:5d} {cyc / ops:8.0f} {w * h:6d} {w * h * ops / cyc:7.2f} {100 * ops / cyc:7.3f}")
