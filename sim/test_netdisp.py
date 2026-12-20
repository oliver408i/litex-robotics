#!/usr/bin/env python3
"""Migen-simulation bench for gateware/netdisp.py (NetDisplayRx).

Drives the receiver's UDP user port with packets (as LiteEth's crossbar would deliver
them: 32-bit words, little-endian bytes, last/last_be/error, IP/port params) and checks
DRAM (LiteDRAM DRAMMemory model, random write stalls) and the UDP replies:
  A  WRITE_565 / WRITE_8888 runs at various x/y/n (odd n for 565), both buffers
  B  bad magic -> rx_bad, nothing written; error-flagged packet -> dropped, rolled back
  C  FLIP waits for the (simulated) scanout to switch, reply carries frame + count
  D  STATUS reply
  E  flood of max-size packets faster than line rate, slow DRAM: every packet is either
     written completely or counted as dropped -- never partially written

Run from the repo root:
    .venv/bin/python sim/test_netdisp.py
"""
import importlib.util
import random
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
LITEX_SETUP = REPO / "litex-setup"
for _p in ["litex", "migen", "litedram", "liteeth"]:
    _cand = LITEX_SETUP / _p
    if _cand.is_dir() and str(_cand) not in sys.path:
        sys.path.insert(0, str(_cand))
sys.path.insert(0, str(REPO))

from migen import Module, Signal                              # noqa: E402
from litex.gen.sim import run_simulation, passive             # noqa: E402
from litedram.common import LiteDRAMNativePort                # noqa: E402
from liteeth.core.udp import LiteEthUDPUserPort               # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "litedram_test_common", LITEX_SETUP / "litedram" / "test" / "common.py")
_ltc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_ltc)
DRAMMemory = _ltc.DRAMMemory

from gateware.netdisp import (NetDisplayRx, OP_WRITE_565, OP_WRITE_8888, OP_FLIP,  # noqa: E402
                              OP_STATUS, OP_REGSEQ, OP_DAU, RS_WRITE, RS_READ, RS_WAIT, RS_DELAY)
from gateware.dau import DAU                                   # noqa: E402
sys.path.insert(0, str(REPO / "sim"))
import test_dau as DM                                          # noqa: E402 (DAU model)
from litex.soc.interconnect import wishbone                    # noqa: E402

AW, DW = 12, 128
NBYTES = (1 << AW) * 16
FB0, FB1, FB2, STRIDE = 0x0000, 0x8000, 0xC000, 256          # 64 px wide rows
HEAP = 0xE000                                                # buf 3: raw resource heap


class DUT(Module):
    def __init__(self, with_dau=False):
        self.udp = LiteEthUDPUserPort(32)
        self.port = LiteDRAMNativePort("write", AW, DW)
        self.active = Signal(32)
        self.submodules.rx = NetDisplayRx(self.udp, self.port, self.active,
                                          fb0=FB0, fb1=FB1, fb2=FB2, heap=HEAP, stride=STRIDE, depth=1024,
                                          wait_cycles=300)
        # REGSEQ bus slave: 256-word scratch memory on the receiver's wishbone master
        self.submodules.sram = wishbone.SRAM(1024, bus=self.rx.wb)
        self.with_dau = with_dau
        if with_dau:
            self.pa = LiteDRAMNativePort("read",  AW, DW)
            self.pb = LiteDRAMNativePort("read",  AW, DW)
            self.pw = LiteDRAMNativePort("write", AW, DW)
            self.submodules.dau = DAU(self.pa, self.pb, self.pw)
            self.comb += [self.rx.dau_cmd.connect(self.dau.cmd),
                          self.rx.dau_cmd_done.eq(self.dau.cmd_done)]


def hdr(op, frame=0, seq=0, x=0, y=0, n=0, buf=0, magic=0x4644):
    return struct.pack("<HBBHHHHHBB", magic, 1, op, frame, seq, x, y, n, buf, 0)


def rgb565_to_xrgb(p):
    r, g, b = p >> 11, (p >> 5) & 63, p & 31
    return 0xff000000 | ((r << 3 | r >> 2) << 16) | ((g << 2 | g >> 4) << 8) | (b << 3 | b >> 2)


def apply_model(mem, pkt):
    magic, ver, op, frame, seq, x, y, n, buf, _ = struct.unpack("<HBBHHHHHBB", pkt[:16])
    if magic != 0x4644 or ver != 1:
        return
    base = (FB0, FB1, FB2, HEAP)[buf & 3] + y * STRIDE + 4 * x
    if op == OP_WRITE_8888:
        for i in range(n):
            v = struct.unpack("<I", pkt[16 + 4 * i:20 + 4 * i])[0]
            if (buf & 3) != 3:
                v |= 0xff000000                 # framebuffers: XRGB; heap: raw
            mem[base + 4 * i:base + 4 * i + 4] = struct.pack("<I", v)
    elif op == OP_WRITE_565:
        for i in range(n):
            p = struct.unpack("<H", pkt[16 + 2 * i:18 + 2 * i])[0]
            mem[base + 4 * i:base + 4 * i + 4] = struct.pack("<I", rgb565_to_xrgb(p))


def run(name, packets, gap=3, wdata_random=0, flood=False, seed=1, with_dau=False):
    """packets: list of (bytes, error_flag). Returns (ok, stats, replies)."""
    rng = random.Random(seed)
    init = bytearray(rng.getrandbits(8) for _ in range(NBYTES))
    dut = DUT(with_dau)
    dram = DRAMMemory(DW, 1 << AW, init=[int.from_bytes(init[i:i + 16], "little")
                                         for i in range(0, NBYTES, 16)])
    replies = []
    state = {}

    def sender():
        s = dut.udp.source
        yield dut.udp.sink.ready.eq(1)
        for pkt, err in packets:
            data = pkt + b"\0" * (-len(pkt) % 4)
            words = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
            for i, w in enumerate(words):
                yield s.valid.eq(1)
                yield s.data.eq(w)
                yield s.last.eq(i == len(words) - 1)
                yield s.error.eq(0xf if (err and i == len(words) // 2) else 0)
                yield s.length.eq(len(pkt))
                yield s.ip_address.eq(0xc0a800fa)
                yield s.src_port.eq(40000)
                yield
                if gap and not flood:
                    yield s.valid.eq(0)
                    for _ in range(gap):
                        yield
            yield s.valid.eq(0)
            for _ in range(0 if flood else 20):
                yield
        for _ in range(60000):
            yield
            if (yield dut.rx.idle) and not (with_dau and (yield dut.dau.status.fields.busy)):
                break
        for _ in range(200):
            yield
        state["rx"] = (yield dut.rx.rx_packets.status)
        state["drop"] = (yield dut.rx.rx_dropped.status)
        state["bad"] = (yield dut.rx.rx_bad.status)
        state["dau_cmds"] = (yield dut.rx.dau_cmds.status)
        state["dau_done"] = (yield dut.rx.dau_done.status)

    @passive
    def scanout():
        # the "frame boundary": latch the requested base every 300 cycles
        t = 0
        yield dut.active.eq(FB0)
        while True:
            yield
            t += 1
            if t % 300 == 0 and (yield dut.rx.flip_req):
                yield dut.active.eq((yield dut.rx.flip_base))
                state.setdefault("flips", []).append(((yield dut.rx.dau_done.status), t))

    @passive
    def tx_monitor():
        cur = []
        while True:
            if (yield dut.udp.sink.valid) and (yield dut.udp.sink.ready):
                cur.append((yield dut.udp.sink.data))
                if (yield dut.udp.sink.last):
                    replies.append(struct.pack(f"<{len(cur)}I", *cur))
                    cur = []
            yield

    gens = [sender(), scanout(), tx_monitor(),
            dram.write_handler(dut.port, wdata_ready_random=wdata_random)]
    if with_dau:
        gens += [dram.read_handler(dut.pa, rdata_valid_random=20),
                 dram.read_handler(dut.pb, rdata_valid_random=20),
                 dram.write_handler(dut.pw, wdata_ready_random=20)]
    run_simulation(dut, gens)
    got = bytearray()
    for v in dram.mem:
        got += v.to_bytes(16, "little")
    return got, init, state, replies


def apply_model3(mem, pkt):
    apply_model(mem, pkt)


def check_mem(got, exp):
    bad = [i for i in range(0, NBYTES, 4) if got[i:i + 4] != exp[i:i + 4]]
    if bad:
        print(f"  {len(bad)} words differ, first 0x{bad[0]:x}: got {got[bad[0]:bad[0]+4].hex()} "
              f"exp {exp[bad[0]:bad[0]+4].hex()}")
    return not bad


def px8888(rng, n):
    return b"".join(struct.pack("<I", rng.getrandbits(32)) for _ in range(n))


def px565(rng, n):
    return b"".join(struct.pack("<H", rng.getrandbits(16)) for _ in range(n))


def main():
    rng = random.Random(5)
    fails = 0

    # A + B + C + D in one stream
    pk = [
        (hdr(OP_WRITE_8888, frame=1, seq=0, x=3, y=2, n=20) + px8888(rng, 20), False),
        (hdr(OP_WRITE_565, frame=1, seq=1, x=0, y=5, n=33) + px565(rng, 33), False),
        (hdr(OP_WRITE_8888, frame=1, seq=2, x=60, y=7, n=4, buf=1) + px8888(rng, 4), False),
        (hdr(OP_WRITE_565, frame=1, seq=3, x=10, y=9, n=1) + px565(rng, 1), False),
        (hdr(OP_WRITE_8888, frame=1, seq=4, x=1, y=1, n=8, magic=0x1234) + px8888(rng, 8), False),
        (hdr(OP_WRITE_8888, frame=1, seq=5, x=1, y=3, n=30) + px8888(rng, 30), True),
        (hdr(OP_FLIP, frame=1, seq=6, n=4, buf=1), False),
        (hdr(OP_STATUS), False),
    ]
    got, init, st, replies = run("basic", pk, gap=2, wdata_random=30)
    exp = bytearray(init)
    for p, err in pk:
        if not err:
            apply_model(exp, p)
    ok = check_mem(got, exp)
    if (st["rx"], st["drop"], st["bad"]) != (7, 1, 1):
        print(f"  counters rx/drop/bad = {st['rx']}/{st['drop']}/{st['bad']}, expected 7/1/1"); ok = False
    byop = {struct.unpack("<HBBHHII", r[:16])[2]: struct.unpack("<HBBHHII", r[:16]) for r in replies}
    if len(replies) != 2 or set(byop) != {0x83, 0x84}:
        print(f"  replies {[r.hex() for r in replies]}, expected one FLIP (0x83) + one STATUS (0x84)"); ok = False
    else:
        m, v, op, fr, gotc, drops, rxp = byop[0x83]
        if (m, v, fr, gotc) != (0x4644, 1, 1, 4):
            print(f"  FLIP reply frame {fr} got {gotc}"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  writes 565/8888, bad magic, error rollback, FLIP, STATUS")
    fails += not ok

    # F non-blocking FLIP + buffer 2: pixel packets right behind a FLIP are written
    #   while the flip waits for the frame boundary, no drops
    pk = [(hdr(OP_WRITE_8888, frame=7, seq=0, x=0, y=1, n=16, buf=2) + px8888(rng, 16), False),
          (hdr(OP_FLIP, frame=7, n=1, buf=2), False)]
    for i in range(6):
        pk.append((hdr(OP_WRITE_565, frame=8, seq=i, x=0, y=10 + i, n=40, buf=0) + px565(rng, 40), False))
    got, init, st, replies = run("nonblock", pk, gap=0, wdata_random=10, seed=3)
    exp = bytearray(init)
    for p, err in pk:
        apply_model3(exp, p)
    ok = check_mem(got, exp)
    if (st["rx"], st["drop"]) != (8, 0):
        print(f"  rx/drop = {st['rx']}/{st['drop']}, expected 8/0"); ok = False
    fl = [struct.unpack("<HBBHHII", r[:16]) for r in replies if struct.unpack("<HBBHHII", r[:16])[2] == 0x83]
    if len(fl) != 1 or fl[0][3:5] != (7, 1):
        print(f"  FLIP replies {fl}"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  non-blocking FLIP, buffer 2, packets processed behind it")
    fails += not ok

    # H resource heap (buf 3): raw bytes kept (alpha / A8 masks), framebuffer writes still XRGB
    pk = [(hdr(OP_WRITE_8888, frame=30, x=2, y=3, n=12, buf=3) + px8888(rng, 12), False),
          (hdr(OP_WRITE_8888, frame=30, x=0, y=9, n=5, buf=3) + bytes([0x00, 0x7f, 0x80, 0xff] * 5), False),
          (hdr(OP_WRITE_8888, frame=30, x=1, y=1, n=6, buf=0) + px8888(rng, 6), False)]
    got, init, st, replies = run("heap", pk, gap=1, seed=6)
    exp = bytearray(init)
    for p, err in pk:
        apply_model(exp, p)
    ok = check_mem(got, exp) and st["rx"] == 3
    print(f"{'PASS' if ok else 'FAIL'}  resource heap writes raw (alpha kept), framebuffer still XRGB")
    fails += not ok

    # G REGSEQ: writes/reads/wait/delay on the bus, reads returned in the reply; then a
    #   sequence whose WAIT times out: error flag, remaining steps skipped
    def step(kind, addr=0, value=0, mask=0):
        return struct.pack("<4I", kind, addr, value, mask)
    seq1 = [step(RS_WRITE, 0x10, 0x12345678), step(RS_WRITE, 0x14, 0xCAFEBABE),
            step(RS_READ, 0x10), step(RS_READ, 0x14),
            step(RS_WAIT, 0x14, 0xBABE, 0xFFFF), step(RS_DELAY, 0, 50), step(RS_READ, 0x10)]
    seq2 = [step(RS_WAIT, 0x10, 0, 0xFFFFFFFF), step(RS_READ, 0x14)]
    pk = [(hdr(OP_REGSEQ, frame=21, n=len(seq1)) + b"".join(seq1), False),
          (hdr(OP_REGSEQ, frame=22, n=len(seq2)) + b"".join(seq2), False)]
    got, init, st, replies = run("regseq", pk, gap=1, seed=4)
    ok = len(replies) == 2
    if ok:
        r1, r2 = replies
        m, v, op, fr, status, nreads, _ = struct.unpack("<HBBHHII", r1[:16])
        vals = list(struct.unpack(f"<{nreads}I", r1[16:16 + 4 * nreads])) if nreads <= 32 else []
        if (op, fr, status, nreads, vals) != (0x85, 21, 7, 3, [0x12345678, 0xCAFEBABE, 0x12345678]):
            print(f"  seq1 reply op {op:#x} frame {fr} status {status:#x} nreads {nreads} vals {[hex(x) for x in vals]}")
            ok = False
        m, v, op, fr, status, nreads, _ = struct.unpack("<HBBHHII", r2[:16])
        if (op, fr, status, nreads) != (0x85, 22, 0x8000, 0):
            print(f"  seq2 reply op {op:#x} frame {fr} status {status:#x} nreads {nreads} (want error, 0 steps)")
            ok = False
    else:
        print(f"  {len(replies)} replies, expected 2")
    print(f"{'PASS' if ok else 'FAIL'}  REGSEQ: write/read/wait/delay on the bus, WAIT timeout aborts")
    fails += not ok

    # I DAU op 6: compact records -> command FIFO -> DAU; addresses computed in hardware;
    #   FLIP held until the ops queued before it completed; ops after the FLIP (next frame)
    #   do not hold it; w == 0 records skipped; n beyond the packet -> rx_bad
    def drec(kind, dbuf, dx, dy, w, h, sbuf=0, sx=0, sy=0, color=0, opa=255):
        return struct.pack("<5I", kind | dbuf << 8 | sbuf << 10 | opa << 16,
                           dx | dy << 16, w | h << 16, sx | sy << 16, color)
    bases = (FB0, FB1, FB2, HEAP)

    def dmodel(mem, rec):
        w0, w1, w2, w3, col = struct.unpack("<5I", rec)
        kind, dbuf, sbuf, opa = w0 & 0xff, w0 >> 8 & 3, w0 >> 10 & 3, w0 >> 16 & 0xff
        w, h = w2 & 0xffff, w2 >> 16
        if not (w and h):
            return 0
        sx, sy = w3 & 0xffff, w3 >> 16
        DM.model(mem, dict(kind=kind, w=w, h=h, color=col, opa=opa,
                           dst=bases[dbuf] + (w1 >> 16) * STRIDE + 4 * (w1 & 0xffff), dst_stride=STRIDE,
                           src=bases[sbuf] + sy * STRIDE + (sx if kind == DM.KIND_FILL_MASK else 4 * sx),
                           src_stride=STRIDE))
        return 1
    img = px8888(rng, 16)                                 # ARGB image row(s) in the heap
    msk = bytes(rng.choice([0, 255, rng.randint(1, 254)]) for _ in range(64))
    recs1 = [drec(DM.KIND_FILL, 1, 0, 0, 64, 40, color=0x123456),       # big: outlasts frames
             drec(DM.KIND_FILL_MASK, 1, 5, 3, 13, 4, sbuf=3, sx=1, sy=4, color=0xff8000, opa=200),
             drec(DM.KIND_BLEND_ARGB, 1, 20, 10, 8, 2, sbuf=3, sx=0, sy=0, opa=180),
             drec(DM.KIND_FILL, 1, 9, 9, 0, 5),                           # w == 0: skipped
             drec(DM.KIND_COPY, 1, 40, 20, 10, 6, sbuf=0, sx=3, sy=2),
             drec(DM.KIND_FILL_OPA, 1, 30, 30, 20, 6, color=0x00ff00, opa=77)]
    recs2 = [drec(DM.KIND_FILL, 2, 0, 0, 64, 20, color=0xabcdef)]       # next frame, buf 2
    pk = [(hdr(OP_WRITE_8888, frame=40, x=0, y=0, n=8, buf=3) + img[:32], False),
          (hdr(OP_WRITE_8888, frame=40, x=0, y=1, n=8, buf=3) + img[32:], False),
          (hdr(OP_WRITE_8888, frame=40, x=0, y=4, n=16, buf=3) + msk, False),
          (hdr(OP_DAU, frame=40, n=len(recs1)) + b"".join(recs1), False),
          (hdr(OP_WRITE_8888, frame=40, x=0, y=50, n=10, buf=1) + px8888(rng, 10), False),  # disjoint
          (hdr(OP_FLIP, frame=40, n=4, buf=1), False),
          (hdr(OP_DAU, frame=41, n=len(recs2)) + b"".join(recs2), False),
          (hdr(OP_DAU, frame=41, n=9) + b"".join(recs2), False)]           # n > records: bad
    got, init, st, replies = run("dau", pk, gap=0, wdata_random=20, seed=8, with_dau=True)
    exp = bytearray(init)
    n_before = 0
    for p, _ in pk[:3] + [pk[4]]:
        apply_model(exp, p)
    for r in recs1:
        n_before += dmodel(exp, r)
    for r in recs2:
        dmodel(exp, r)
    ok = check_mem(got, exp)
    if (st["dau_cmds"], st["dau_done"], st["bad"]) != (n_before + 1, n_before + 1, 1):
        print(f"  dau cmds/done/bad = {st['dau_cmds']}/{st['dau_done']}/{st['bad']}, "
              f"expected {n_before + 1}/{n_before + 1}/1"); ok = False
    flips = st.get("flips", [])
    if len(flips) != 1 or flips[0][0] < n_before:
        print(f"  flips (dau_done at switch, t) {flips}, need dau_done >= {n_before}"); ok = False
    fl = [struct.unpack("<HBBHHII", r[:16]) for r in replies if r[3] == 0x83]
    if len(fl) != 1 or fl[0][3:5] != (40, 5):          # 4 pixel packets + 1 DAU packet
        print(f"  FLIP replies {fl}, expected one for frame 40 counting 5 packets"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  DAU op 6: hw addresses, FLIP waits for earlier ops only "
          f"(switched at t={flips[0][1] if flips else '-'} with {flips[0][0] if flips else '-'}/{n_before} done), "
          f"w=0 skipped, short packet rejected")
    fails += not ok

    # E flood: back-to-back max-size packets, slow DRAM
    pk = []
    for i in range(14):
        if i % 2:
            pk.append((hdr(OP_WRITE_565, frame=2, seq=i, x=0, y=i * 12, n=726)[:16]
                       + px565(rng, 726), False))
        else:
            pk.append((hdr(OP_WRITE_8888, frame=2, seq=i, x=0, y=i * 12, n=363)
                       + px8888(rng, 363), False))
    # rows are 64 px wide here: n > 64 wraps into the following rows, which is fine for
    # the test (contiguous run), and the model does the same linear write.
    got, init, st, _ = run("flood", pk, flood=True, wdata_random=60, seed=2)
    ok = True
    if st["rx"] + st["drop"] != len(pk):
        print(f"  rx {st['rx']} + drop {st['drop']} != {len(pk)}"); ok = False
    # every packet fully written or not at all: try to explain memory with a subset
    exp = bytearray(init)
    for p, _ in pk:
        e2 = bytearray(exp)
        apply_model(e2, p)
        base = struct.unpack("<HBBHHHHHBB", p[:16])
        off = FB0 + base[6] * STRIDE + 4 * base[5]
        ln = 4 * base[7]
        if got[off:off + ln] == e2[off:off + ln]:
            exp = e2                        # this packet landed (fully)
    ok &= check_mem(got, exp)
    print(f"{'PASS' if ok else 'FAIL'}  flood: {st['rx']} written, {st['drop']} dropped whole, no partial writes")
    fails += not ok
    print(f"{6 - fails}/6 passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
