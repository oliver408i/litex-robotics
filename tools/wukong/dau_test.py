#!/usr/bin/env python3
"""Hardware test of the DAU blitter, driven entirely from the host over Etherbone.

Writes a random image into a scratch DDR3 window, runs random DAU ops by poking its
CSRs directly (no CPU involvement, so no cache questions), reads the window back and
compares every byte with the Python model from fpga-mcu sim/test_dau.py. Also times
a full-screen-sized FILL with the dau_cycles counter.

    dau_test.py <csr.csv> [--ops N] [--seed S]

The scratch window (SCRATCH, 256 KiB) must not be in use by the running firmware;
default 0x48000000 (128 MiB into DDR3, far above anything lvgltest touches).
"""
import random
import struct
import sys
import os
import time

sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu/sim")
import test_dau as M                                           # noqa: E402  (model only)
from litex.tools.remote.comm_udp import CommUDP                # noqa: E402

SCRATCH = 0x48000000
SIZE = 256 * 1024

csr = {}
for line in open(sys.argv[1]):
    f = line.strip().split(",")
    if len(f) >= 3 and f[0] == "csr_register":
        csr[f[1]] = int(f[2], 0)
NOPS = int(sys.argv[sys.argv.index("--ops") + 1]) if "--ops" in sys.argv else 40
SEED = int(sys.argv[sys.argv.index("--seed") + 1]) if "--seed" in sys.argv else 1

c = CommUDP("192.168.0.51", 1234, timeout=0.5)
c.open()


def wr(name, v):
    c.write(csr["dau_" + name], v)


def rd(name):
    return c.read(csr["dau_" + name])


def mem_write(base, data):
    words = struct.unpack(f"<{len(data)//4}I", data)
    for i in range(0, len(words), 255):
        c.write(base + 4 * i, list(words[i:i + 255]))
        time.sleep(float(os.environ.get("EB_PACE", "0.001")))   # write bursts wedge Etherbone


def mem_read(base, n):
    words = []
    for i in range(0, n // 4, 255):
        words += c.read(base + 4 * i, min(255, n // 4 - i), burst="incr")
    return bytearray(struct.pack(f"<{len(words)}I", *words))


def run_op(op):
    wr("dst_addr", SCRATCH + op["dst"])
    wr("dst_stride", op["dst_stride"])
    wr("src_addr", SCRATCH + op["src"])
    wr("src_stride", op["src_stride"])
    wr("size", (op["h"] << 16) | op["w"])
    wr("color", op["color"])
    wr("opa", op["opa"])
    wr("op", op["kind"] | (1 << 8))
    t0 = time.time()
    while rd("status") & 1:
        if time.time() - t0 > 1:
            raise RuntimeError("DAU stuck busy")


def rand_op(rng):
    kind = rng.choice([M.KIND_FILL, M.KIND_FILL_OPA, M.KIND_FILL_MASK,
                       M.KIND_COPY, M.KIND_BLEND_ARGB, M.KIND_BLEND_OPA])
    w, h = rng.randint(1, 200), rng.randint(1, 40)
    op = dict(kind=kind, w=w, h=h, color=rng.getrandbits(32),
              opa=rng.choice([0, 255, rng.randint(1, 254)]),
              dst=0x10000 + 4 * rng.randint(0, 15), dst_stride=4 * (w + rng.randint(0, 40)))
    if kind == M.KIND_FILL_MASK:
        op.update(src=0x30000 + rng.randint(0, 63), src_stride=w + rng.randint(0, 33))
    else:
        op.update(src=0x30000 + 4 * rng.randint(0, 15), src_stride=4 * (w + rng.randint(0, 40)))
    return op


rng = random.Random(SEED)
names = {M.KIND_FILL: "FILL", M.KIND_FILL_OPA: "FILL_OPA", M.KIND_FILL_MASK: "FILL_MASK",
         M.KIND_COPY: "COPY", M.KIND_BLEND_ARGB: "BLEND_ARGB", M.KIND_BLEND_OPA: "BLEND_OPA"}
img = bytearray(rng.getrandbits(8) for _ in range(SIZE))
mem_write(SCRATCH, img)
exp = bytearray(img)
fails = 0
ops0 = rd("ops")
for i in range(NOPS):
    op = rand_op(rng)
    M.model(exp, op)
    run_op(op)
    got = mem_read(SCRATCH, SIZE)
    if got != exp:
        bad = [j for j in range(0, SIZE, 4) if got[j:j + 4] != exp[j:j + 4]]
        print(f"op {i} {names[op['kind']]} {op['w']}x{op['h']}: {len(bad)} words differ, first "
              f"+0x{bad[0]:x} got {M.rd32(got, bad[0]):08x} exp {M.rd32(exp, bad[0]):08x}")
        fails += 1
        exp = got          # resync and keep going
print(f"{NOPS - fails}/{NOPS} random ops match the model; ops counter +{rd('ops') - ops0}")

# Throughput: 1024x600 FILL into the scratch area (stride 4096 like the framebuffer).
c0 = rd("cycles")
run_op(dict(kind=M.KIND_FILL, w=1024, h=60, color=0x123456, opa=255, dst=0, dst_stride=4096,
            src=0, src_stride=0))
dc = rd("cycles") - c0
print(f"FILL 1024x60: {dc} cycles = {1024*60/dc:.2f} px/cycle "
      f"({1024*60*4/dc*100e6/1e6:.0f} MB/s at 100 MHz)")
c0 = rd("cycles")
run_op(dict(kind=M.KIND_FILL_OPA, w=1024, h=60, color=0x123456, opa=99, dst=0, dst_stride=4096,
            src=0, src_stride=0))
dc = rd("cycles") - c0
print(f"FILL_OPA 1024x60 (read+write): {dc} cycles = {1024*60/dc:.2f} px/cycle")
c.close()
sys.exit(1 if fails else 0)
