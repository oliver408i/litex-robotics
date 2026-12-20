#!/usr/bin/env python3
"""Migen-simulation bench for gateware/rawether.py (RawEthPort + NetDispFrontMux) in front
of the real NetDisplayRx.

A fake LiteEth MAC crossbar port (8-bit) carries raw-EtherType frames; a 32-bit UDP user
port carries the same protocol over UDP. Cases:
  A  raw WRITE_8888 rows (incl. a short packet that Ethernet pads to 46 bytes) land in DRAM;
     raw FLIP -> reply frame on the MAC port, addressed to the sender's MAC, EtherType 0x88B5
  B  UDP and raw interleaved: both paths write, STATUS over UDP is answered over UDP and
     STATUS over raw is answered raw
  C  a raw frame that starts while a UDP packet is being forwarded is dropped whole and
     counted (collisions); the UDP packet is unaffected
  D  max-size raw packet (1500-byte payload, 371 XRGB8888 px) with the receive buffer
     sized for it: written completely

Run from the repo root:
    .venv/bin/python sim/test_rawether.py
"""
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
sys.path.insert(0, str(REPO / "sim"))

from migen import Module, Signal                               # noqa: E402
from litex.gen.sim import run_simulation, passive              # noqa: E402
from litedram.common import LiteDRAMNativePort                 # noqa: E402
from liteeth.core.udp import LiteEthUDPUserPort                # noqa: E402
from liteeth.mac.common import LiteEthMACUserPort              # noqa: E402

import test_netdisp as TN                                      # noqa: E402 (models, DRAM)
from gateware.netdisp import NetDisplayRx, OP_WRITE_8888, OP_FLIP, OP_STATUS  # noqa: E402
from gateware.rawether import RawEthPort, NetDispFrontMux, ETHERTYPE_NETDISP   # noqa: E402

FPGA_MAC = 0x10e2d5000000
HOST_MAC = 0x02a1b2c3d4e5
AW, DW = TN.AW, TN.DW
NBYTES = TN.NBYTES


class DUT(Module):
    def __init__(self):
        self.mac = LiteEthMACUserPort(8)
        self.udp = LiteEthUDPUserPort(32)
        self.submodules.raw = RawEthPort(self.mac, FPGA_MAC, cd="sys")
        self.submodules.mux = NetDispFrontMux(self.udp, self.raw.port)
        self.port = LiteDRAMNativePort("write", AW, DW)
        self.active = Signal(32)
        self.submodules.rx = NetDisplayRx(self.mux.port, self.port, self.active,
                                          fb0=TN.FB0, fb1=TN.FB1, fb2=TN.FB2, heap=TN.HEAP,
                                          stride=TN.STRIDE, depth=1024, wait_cycles=300)


def run(events, seed=1):
    """events: list of (path, bytes, start_delay) -- path 'raw' or 'udp'. The two paths
    are driven by independent generators; a 'udp' event may overlap a 'raw' one."""
    rng = random.Random(seed)
    init = bytearray(rng.getrandbits(8) for _ in range(NBYTES))
    dut = DUT()
    dram = TN.DRAMMemory(DW, 1 << AW, init=[int.from_bytes(init[i:i + 16], "little")
                                            for i in range(0, NBYTES, 16)])
    out = {"raw_tx": [], "udp_tx": []}

    def raw_sender():
        s = dut.mac.source
        t = 0
        for path, pkt, start in events:
            if path != "raw":
                continue
            while t < start:
                yield; t += 1
            frame = pkt + b"\0" * max(0, 46 - len(pkt))        # Ethernet minimum payload
            for i, byte in enumerate(frame):
                yield s.valid.eq(1)
                yield s.data.eq(byte)
                yield s.last.eq(i == len(frame) - 1)
                yield s.last_be.eq(i == len(frame) - 1)
                yield s.sender_mac.eq(HOST_MAC)
                yield s.target_mac.eq(FPGA_MAC)
                yield s.ethernet_type.eq(ETHERTYPE_NETDISP)
                yield
                t += 1
                while not (yield s.ready):
                    yield; t += 1
            yield s.valid.eq(0)
            yield; t += 1

    def udp_sender():
        s = dut.udp.source
        t = 0
        for path, pkt, start in events:
            if path != "udp":
                continue
            while t < start:
                yield; t += 1
            data = pkt + b"\0" * (-len(pkt) % 4)
            words = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
            for i, w in enumerate(words):
                yield s.valid.eq(1)
                yield s.data.eq(w)
                yield s.last.eq(i == len(words) - 1)
                yield s.length.eq(len(pkt))
                yield s.ip_address.eq(0xc0a800fa)
                yield s.src_port.eq(40000)
                yield
                t += 1
                # UDP words arrive at most every 4 cycles (8-bit core at 125 MHz)
                yield s.valid.eq(0)
                for _ in range(3):
                    yield; t += 1
            yield s.valid.eq(0)

    def finisher():
        yield dut.udp.sink.ready.eq(1)
        yield dut.mac.sink.ready.eq(1)
        for _ in range(max(e[2] for e in events) + 30000):
            yield
            if (yield dut.rx.idle) and len(out["raw_tx"]) + len(out["udp_tx"]) >= out.get("want", 0):
                pass
        out["rx"] = (yield dut.rx.rx_packets.status)
        out["drop"] = (yield dut.rx.rx_dropped.status)
        out["bad"] = (yield dut.rx.rx_bad.status)
        out["coll"] = (yield dut.mux.collisions.status)

    @passive
    def scanout():
        t = 0
        while True:
            yield
            t += 1
            if t % 300 == 0 and (yield dut.rx.flip_req):
                yield dut.active.eq((yield dut.rx.flip_base))

    @passive
    def raw_tx_mon():
        cur, hdr = [], None
        while True:
            s = dut.mac.sink
            if (yield s.valid) and (yield s.ready):
                if not cur:
                    hdr = ((yield s.target_mac), (yield s.sender_mac), (yield s.ethernet_type))
                cur.append((yield s.data))
                if (yield s.last):
                    out["raw_tx"].append((hdr, bytes(cur)))
                    cur = []
            yield

    @passive
    def udp_tx_mon():
        cur = []
        while True:
            s = dut.udp.sink
            if (yield s.valid) and (yield s.ready):
                cur.append((yield s.data))
                if (yield s.last):
                    out["udp_tx"].append(((yield s.ip_address), (yield s.dst_port),
                                          struct.pack(f"<{len(cur)}I", *cur)))
                    cur = []
            yield

    run_simulation(dut, [raw_sender(), udp_sender(), finisher(), scanout(), raw_tx_mon(), udp_tx_mon(),
                         dram.write_handler(dut.port, wdata_ready_random=20)])
    got = bytearray()
    for v in dram.mem:
        got += v.to_bytes(16, "little")
    return got, init, out


def main():
    rng = random.Random(9)
    fails = 0
    hdr, px = TN.hdr, TN.px8888

    # A: raw writes + raw FLIP
    pk = [hdr(OP_WRITE_8888, frame=3, seq=0, x=2, y=1, n=24, buf=1) + px(rng, 24),
          hdr(OP_WRITE_8888, frame=3, seq=1, x=5, y=4, n=3, buf=1) + px(rng, 3),   # 28 B -> padded
          hdr(OP_FLIP, frame=3, n=2, buf=1)]
    ev = [("raw", p, 0) for p in pk]
    got, init, o = run(ev, seed=1)
    exp = bytearray(init)
    for p in pk:
        TN.apply_model(exp, p)
    ok = TN.check_mem(got, exp)
    fl = [(h, struct.unpack("<HBBHHII", d[:16])) for h, d in o["raw_tx"]]
    if len(fl) != 1 or fl[0][0] != (HOST_MAC, FPGA_MAC, ETHERTYPE_NETDISP) or fl[0][1][2:5] != (0x83, 3, 2):
        print(f"  raw replies {fl}"); ok = False
    if o["udp_tx"] or (o["rx"], o["drop"], o["bad"]) != (3, 0, 0):
        print(f"  udp replies {o['udp_tx']}, rx/drop/bad {o['rx']}/{o['drop']}/{o['bad']}"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  A raw writes (incl. padded short frame) + raw FLIP reply to sender MAC")
    fails += not ok

    # B: interleaved paths, STATUS answered on the path it came from
    pu = [hdr(OP_WRITE_8888, frame=5, x=0, y=10, n=16, buf=0) + px(rng, 16), hdr(OP_STATUS, frame=5)]
    pr = [hdr(OP_WRITE_8888, frame=5, x=0, y=20, n=16, buf=0) + px(rng, 16), hdr(OP_STATUS, frame=6)]
    ev = [("udp", pu[0], 0), ("udp", pu[1], 2000), ("raw", pr[0], 400), ("raw", pr[1], 3000)]
    got, init, o = run(ev, seed=2)
    exp = bytearray(init)
    for p in pu + pr:
        TN.apply_model(exp, p)
    ok = TN.check_mem(got, exp)
    if len(o["udp_tx"]) != 1 or o["udp_tx"][0][:2] != (0xc0a800fa, 40000) or o["udp_tx"][0][2][3] != 0x84:
        print(f"  udp replies {o['udp_tx']}"); ok = False
    if len(o["raw_tx"]) != 1 or o["raw_tx"][0][1][3] != 0x84 or o["raw_tx"][0][0][0] != HOST_MAC:
        print(f"  raw replies {o['raw_tx']}"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  B UDP + raw interleaved, replies routed back per path")
    fails += not ok

    # C: raw frame starting in the middle of a (slow) UDP packet -> dropped, counted
    pu = [hdr(OP_WRITE_8888, frame=7, x=0, y=30, n=60, buf=0) + px(rng, 60)]
    pr = [hdr(OP_WRITE_8888, frame=7, x=0, y=40, n=8, buf=0) + px(rng, 8)]
    ev = [("udp", pu[0], 0), ("raw", pr[0], 100)]
    got, init, o = run(ev, seed=3)
    exp = bytearray(init)
    TN.apply_model(exp, pu[0])                           # raw one must NOT land
    ok = TN.check_mem(got, exp)
    if (o["coll"], o["rx"]) != (1, 1):
        print(f"  collisions {o['coll']} rx {o['rx']}"); ok = False
    print(f"{'PASS' if ok else 'FAIL'}  C raw frame colliding with a UDP packet dropped whole (collisions={o['coll']})")
    fails += not ok

    # D: max-size raw packet
    pr = [hdr(OP_WRITE_8888, frame=9, x=0, y=50, n=371, buf=0) + px(rng, 371)]
    assert len(pr[0]) == 1500
    got, init, o = run([("raw", pr[0], 0)], seed=4)
    exp = bytearray(init)
    TN.apply_model(exp, pr[0])
    ok = TN.check_mem(got, exp) and (o["rx"], o["drop"]) == (1, 0)
    print(f"{'PASS' if ok else 'FAIL'}  D 1500-byte raw payload written completely (rx {o['rx']} drop {o['drop']})")
    fails += not ok

    print(f"{4 - fails}/4 passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
