#!/usr/bin/env python3
"""Migen-simulation bench for gateware/dau.py (DAU 2D blitter).

Real DAU gateware (readers, blend pipeline, packer, op queue) against LiteDRAM's
DRAMMemory port model with random read-latency / write-ready stalls. Each case runs an
op on a random memory image and compares the WHOLE memory with a Python model, so
writes outside the rectangle (bad byte enables, row/stride walk errors) fail too.

Coverage: every op kind; unaligned x (all 4 pixel phases in a DRAM word); widths 1..;
odd strides; A8 masks at odd byte offsets and strides; alpha 0/255 edges; two ops
issued back to back through the queue slot.

Run from the repo root:
    .venv/bin/python sim/test_dau.py
"""
import random
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
LITEX_SETUP = REPO / "litex-setup"
for _p in ["litex", "migen", "litedram"]:
    _cand = LITEX_SETUP / _p
    if _cand.is_dir() and str(_cand) not in sys.path:
        sys.path.insert(0, str(_cand))
sys.path.insert(0, str(REPO))

from migen import Module                                       # noqa: E402
from litex.gen.sim import run_simulation                       # noqa: E402
from litedram.common import LiteDRAMNativePort                 # noqa: E402
import importlib.util                                          # noqa: E402
_spec = importlib.util.spec_from_file_location(                # litedram/test is not a package on sys.path
    "litedram_test_common", LITEX_SETUP / "litedram" / "test" / "common.py")
_ltc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_ltc)
DRAMMemory = _ltc.DRAMMemory

from gateware.dau import (DAU, KIND_FILL, KIND_FILL_OPA, KIND_FILL_MASK,   # noqa: E402
                          KIND_COPY, KIND_BLEND_ARGB, KIND_BLEND_OPA)

DW = 128
AW = 12                       # 4096 words = 64 KiB of simulated DRAM
NBYTES = (1 << AW) * DW // 8


class DUT(Module):
    def __init__(self):
        self.pa = LiteDRAMNativePort("read",  AW, DW)
        self.pb = LiteDRAMNativePort("read",  AW, DW)
        self.pw = LiteDRAMNativePort("write", AW, DW)
        self.submodules.dau = DAU(self.pa, self.pb, self.pw)


def div255(x):
    return (x + 1 + (x >> 8)) >> 8


def mix(f, b, a):
    out = 0
    for c in range(3):
        fc, bc = (f >> 8 * c) & 0xff, (b >> 8 * c) & 0xff
        out |= div255(fc * a + bc * (255 - a)) << 8 * c
    return out | 0xff000000


def rd32(mem, a):
    return int.from_bytes(mem[a:a + 4], "little")


def wr32(mem, a, v):
    mem[a:a + 4] = v.to_bytes(4, "little")


def model(mem, op):
    k, w, h = op["kind"], op["w"], op["h"]
    for y in range(h):
        for x in range(w):
            d = op["dst"] + y * op["dst_stride"] + 4 * x
            s = op["src"] + y * op["src_stride"]
            bg = rd32(mem, d)
            if k == KIND_FILL:
                v = mix(op["color"], bg, 255)
            elif k == KIND_FILL_OPA:
                v = mix(op["color"], bg, op["opa"])
            elif k == KIND_FILL_MASK:
                v = mix(op["color"], bg, div255(mem[s + x] * op["opa"]))
            elif k == KIND_COPY:
                v = mix(rd32(mem, s + 4 * x), bg, 255)
            elif k == KIND_BLEND_ARGB:
                sp = rd32(mem, s + 4 * x)
                v = mix(sp, bg, div255((sp >> 24) * op["opa"]))
            elif k == KIND_BLEND_OPA:
                v = mix(rd32(mem, s + 4 * x), bg, op["opa"])
            wr32(mem, d, v)


def to_words(mem):
    return [int.from_bytes(mem[i:i + 16], "little") for i in range(0, NBYTES, 16)]


def from_words(words):
    out = bytearray()
    for v in words:
        out += v.to_bytes(16, "little")
    return out


def run(ops, seed, via="csr"):
    rng = random.Random(seed)
    mem = bytearray(rng.getrandbits(8) for _ in range(NBYTES))
    # Give ARGB sources some exact 0 / 255 alphas.
    for i in range(3, NBYTES, 4):
        r = rng.random()
        if r < 0.15:
            mem[i] = 0
        elif r < 0.3:
            mem[i] = 255
    exp = bytearray(mem)
    for op in ops:
        model(exp, op)

    dut = DUT()
    dram = DRAMMemory(DW, 1 << AW, init=to_words(mem))
    state = {"done": False}

    def csr_op(op):
        d = dut.dau
        yield from d.dst_addr.write(op["dst"])
        yield from d.dst_stride.write(op["dst_stride"])
        yield from d.src_addr.write(op["src"])
        yield from d.src_stride.write(op["src_stride"])
        yield from d.size.write((op["h"] << 16) | op["w"])
        yield from d.color.write(op["color"])
        yield from d.opa.write(op["opa"])
        yield from d.op.write(op["kind"] | (1 << 8))
        # The start pulse lands a cycle after write() returns; on the CPU the CSR
        # write completes before the next CSR read, so don't poll can_accept early.
        yield
        yield

    def cmd_op(op):
        c = dut.dau.cmd
        for _ in range(rng.choice([0, 0, 1, 5])):        # random gaps between records
            yield
        yield c.kind.eq(op["kind"])
        yield c.dst_addr.eq(op["dst"])
        yield c.dst_stride.eq(op["dst_stride"])
        yield c.src_addr.eq(op["src"])
        yield c.src_stride.eq(op["src_stride"])
        yield c.size.eq((op["h"] << 16) | op["w"])
        yield c.color.eq(op["color"])
        yield c.opa.eq(op["opa"])
        yield c.tag.eq(1)
        yield c.valid.eq(1)
        yield
        while not (yield c.ready):
            yield
        yield c.valid.eq(0)

    def bench():
        for i, op in enumerate(ops):
            use_cmd = via == "cmd" or (via == "mixed" and i % 2)
            if use_cmd:
                yield from cmd_op(op)
                continue
            # Queue it as soon as the slot is free (exercises back-to-back ops).
            while not (yield dut.dau.status.fields.can_accept):
                yield
            yield from csr_op(op)
        for _ in range(4):
            yield
        for _ in range(400000):
            if not (yield dut.dau.status.fields.busy):
                break
            yield
        else:
            raise RuntimeError("DAU stuck busy")
        for _ in range(50):
            yield
        state["ops"] = (yield dut.dau.ops.status)
        state["done"] = True

    state["cmd_done"] = 0

    def count_cmd_done():
        while not state["done"]:
            state["cmd_done"] += (yield dut.dau.cmd_done)
            yield

    run_simulation(dut, [bench(), count_cmd_done(),
                         dram.read_handler(dut.pa, rdata_valid_random=30),
                         dram.read_handler(dut.pb, rdata_valid_random=30),
                         dram.write_handler(dut.pw, wdata_ready_random=30)])
    assert state["done"]
    got = from_words(dram.mem)
    bad = [i for i in range(0, NBYTES, 4) if got[i:i + 4] != exp[i:i + 4]]
    n_cmd = sum(1 for i in range(len(ops)) if via == "cmd" or (via == "mixed" and i % 2))
    if state["cmd_done"] != n_cmd:
        print(f"  cmd_done pulses {state['cmd_done']} != {n_cmd}")
        return False
    if state["ops"] != len(ops):
        print(f"  ops counter {state['ops']} != {len(ops)}")
        return False
    if bad:
        print(f"  {len(bad)} words differ, first at 0x{bad[0]:x}: "
              f"got {rd32(got, bad[0]):08x} exp {rd32(exp, bad[0]):08x} "
              f"was {rd32(mem, bad[0]):08x}")
        return False
    return True


def rand_op(rng, kind, w=None, h=None):
    w = w or rng.randint(1, 24)
    h = h or rng.randint(1, 6)
    dst_stride = 4 * (w + rng.randint(0, 9))
    op = dict(kind=kind, w=w, h=h, color=rng.getrandbits(32),
              opa=rng.choice([0, 255, rng.randint(1, 254)]),
              dst=0x4000 + 4 * rng.randint(0, 7), dst_stride=dst_stride)
    if kind == KIND_FILL_MASK:
        op.update(src=0x8000 + rng.randint(0, 31), src_stride=w + rng.randint(0, 17))
    else:
        op.update(src=0xa000 + 4 * rng.randint(0, 7), src_stride=4 * (w + rng.randint(0, 9)))
    return op


def main():
    rng = random.Random(1)
    kinds = {KIND_FILL: "FILL", KIND_FILL_OPA: "FILL_OPA", KIND_FILL_MASK: "FILL_MASK",
             KIND_COPY: "COPY", KIND_BLEND_ARGB: "BLEND_ARGB", KIND_BLEND_OPA: "BLEND_OPA"}
    cases = []
    for k, name in kinds.items():
        cases.append((f"{name} 1x1", [rand_op(rng, k, 1, 1)]))
        for i in range(3):
            cases.append((f"{name} rand{i}", [rand_op(rng, k)]))
    # Back-to-back: second op reads what the first wrote (same dst).
    o1 = rand_op(rng, KIND_FILL, 10, 3)
    o2 = dict(rand_op(rng, KIND_FILL_MASK, 10, 3), dst=o1["dst"], dst_stride=o1["dst_stride"])
    o3 = rand_op(rng, KIND_BLEND_ARGB, 7, 2)
    cases.append(("queue FILL->FILL_MASK->BLEND_ARGB", [o1, o2, o3]))

    # Command stream port: a burst of mixed ops pushed back to back, and CSR/stream mixed.
    burst = [rand_op(rng, k) for k in [KIND_FILL, KIND_COPY, KIND_FILL_MASK, KIND_BLEND_ARGB,
                                       KIND_FILL_OPA, KIND_BLEND_OPA, KIND_FILL, KIND_COPY]]
    cases.append(("cmd port burst x8", burst, "cmd"))
    cases.append(("cmd port + CSR mixed x8", [rand_op(rng, k) for k in kinds] + [rand_op(rng, KIND_FILL)] * 2, "mixed"))

    fails = 0
    for i, (name, ops, *via) in enumerate(cases):
        ok = run(ops, seed=100 + i, via=via[0] if via else "csr")
        print(f"{'PASS' if ok else 'FAIL'}  {name}")
        fails += not ok
    print(f"{len(cases) - fails}/{len(cases)} passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
