#!/usr/bin/env python3
"""Migen-simulation bench for gateware/video_overlay.py (VideoOverlay).

A tiny video timing (16x6 active, blanking and vsync lines) streams base pixels through
the real VideoOverlay gateware (address generator, LiteDRAMDMAReader, AsyncFIFO,
converter, blend pipeline) against LiteDRAM's DRAMMemory model with random read
latency. Every active output pixel of every frame is compared with a Python model:
blend inside the window, untouched outside. Cases: windows at different positions and
sizes, an alpha mix including exact 0 and 255, base swap between frames (base_active),
and a disabled overlay (pure passthrough).

Run from the repo root:
    .venv/bin/python sim/test_video_overlay.py
"""
import importlib.util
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
from litex.gen.sim import run_simulation, passive              # noqa: E402
from litedram.common import LiteDRAMNativePort                 # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "litedram_test_common", LITEX_SETUP / "litedram" / "test" / "common.py")
_ltc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_ltc)
DRAMMemory = _ltc.DRAMMemory

from gateware.video_overlay import VideoOverlay                # noqa: E402

DW, AW = 128, 10
HA, VA = 16, 6                 # active
HB, VSYNC_LINES, VBP = 4, 2, 2


def div255(x):
    return (x + 1 + (x >> 8)) >> 8


def base_px(x, y, f):
    return ((x * 13 + f * 7) & 0xff) << 16 | ((y * 29 + x) & 0xff) << 8 | ((f * 31 + y * 3) & 0xff)


def blend(ov, b):
    a = ov >> 24
    out = 0
    for c in range(3):
        oc, bc = (ov >> 8 * c) & 0xff, (b >> 8 * c) & 0xff
        out |= div255(oc * a + bc * (255 - a)) << 8 * c
    return out


class DUT(Module):
    def __init__(self):
        self.port = LiteDRAMNativePort("read", AW, DW)
        self.submodules.ov = VideoOverlay(self.port, clock_domain="sys", fifo_depth=16)


def run(name, enable, x0, y0, w, h, frames=3, swap_base=False, seed=1):
    rng = random.Random(seed)
    words = []
    bufs = [0x100, 0x200]           # word addresses -> byte 0x1000, 0x2000
    mem = [0] * (1 << AW)
    ovpix = {}
    for bi, wa in enumerate(bufs):
        px = []
        for _ in range(w * h):
            a = rng.choice([0, 255, rng.randint(1, 254)])
            px.append(a << 24 | rng.getrandbits(24))
        ovpix[bi] = px
        for i in range(0, len(px), 4):
            v = 0
            for j in range(4):
                v |= px[i + j] << 32 * j
            mem[wa + i // 4] = v
    dut = DUT()
    dram = DRAMMemory(DW, 1 << AW, init=mem)
    got = []          # list of frames, each a list of rows of pixels
    state = {"uf": None}

    def driver():
        o = dut.ov
        yield from o.base.write(bufs[0] * 16)
        yield from o.pos.write(y0 << 16 | x0)
        yield from o.size.write(h << 16 | w)
        yield from o.enable.write(1 if enable else 0)
        yield dut.ov.source.ready.eq(1)
        for f in range(frames):
            if swap_base and f == 2:
                yield from o.base.write(bufs[1] * 16)     # takes effect next frame start
            # vsync lines
            for _ in range(VSYNC_LINES):
                for _ in range(HA + HB):
                    # like VideoFrameBuffer: valid only during de, sync still toggles
                    yield o.sink.valid.eq(0); yield o.sink.vsync.eq(1); yield o.sink.de.eq(0)
                    yield
            for line in range(VBP + VA):
                for p in range(HB + HA):
                    act = line >= VBP and p >= HB
                    yield o.sink.vsync.eq(0); yield o.sink.hsync.eq(p < 2)
                    yield o.sink.de.eq(act)
                    yield o.sink.valid.eq(act)
                    v = base_px(p - HB, line - VBP, f) if act else 0
                    yield o.sink.r.eq(v >> 16 & 0xff); yield o.sink.g.eq(v >> 8 & 0xff)
                    yield o.sink.b.eq(v & 0xff)
                    yield
        for _ in range(10):
            yield o.sink.valid.eq(0); yield o.sink.vsync.eq(1); yield o.sink.de.eq(0)
            yield
        state["uf"] = (yield dut.ov.underflow.status)

    @passive
    def monitor():
        cur, row, vs_prev, de_prev = None, [], 0, 0
        while True:
            s = dut.ov.source
            if (yield s.ready):                            # every clock is a beat
                vs, de = (yield s.vsync), (yield s.de)
                if not de and de_prev and cur is not None:      # close the row first
                    cur.append(row); row = []
                if vs and not vs_prev:
                    if cur is not None:
                        got.append(cur)
                    cur = []
                if de:
                    row.append((yield s.r) << 16 | (yield s.g) << 8 | (yield s.b))
                vs_prev, de_prev = vs, de
            yield

    run_simulation(dut, [driver(), monitor(), dram.read_handler(dut.port, rdata_valid_random=20)])
    ok = True
    for f in range(1, frames):          # frame 0: enable crosses domains, takes effect next frame
        if f >= len(got) or len(got[f]) != VA:
            print(f"  frame {f}: got {len(got[f]) if f < len(got) else 0} rows")
            return False
        bi = 1 if (swap_base and f >= 2) else 0   # written before frame 2 starts
        for yy in range(VA):
            for xx in range(HA):
                b = base_px(xx, yy, f)
                inwin = enable and x0 <= xx < x0 + w and y0 <= yy < y0 + h
                e = blend(ovpix[bi][(yy - y0) * w + (xx - x0)], b) if inwin else b
                g = got[f][yy][xx]
                if g != e:
                    print(f"  frame {f} ({xx},{yy}): got {g:06x} exp {e:06x} (base {b:06x})")
                    ok = False
                    break
            if not ok:
                break
    if ok and enable and state["uf"]:
        print(f"  underflow {state['uf']}")
        ok = False
    return ok


def main():
    cases = [
        ("window 8x3 at (3,1)", dict(enable=True, x0=3, y0=1, w=8, h=3)),
        ("window 4x1 at (12,5)", dict(enable=True, x0=12, y0=5, w=4, h=1)),
        ("full screen 16x6", dict(enable=True, x0=0, y0=0, w=16, h=6)),
        ("base swap -> frame 2", dict(enable=True, x0=2, y0=2, w=8, h=2, frames=4, swap_base=True)),
        ("disabled = passthrough", dict(enable=False, x0=0, y0=0, w=16, h=6)),
    ]
    fails = 0
    for i, (name, kw) in enumerate(cases):
        ok = run(name, seed=10 + i, **kw)
        print(f"{'PASS' if ok else 'FAIL'}  {name}")
        fails += not ok
    print(f"{len(cases) - fails}/{len(cases)} passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
