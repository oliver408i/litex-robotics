#!/usr/bin/env python3
"""Migen-simulation bench for gateware/spi_ctl.py (SPICtl + RegSeqEngine).

A bit-banged SPI master (mode 0, MSB first, ~12 sys clocks per bit) drives the real
gateware; a wishbone SRAM is the bus slave. Cases:
  A  REGSEQ with writes, reads, a satisfied WAIT and a DELAY; results read back over MISO
  B  REGSEQ whose WAIT times out -> error bit, remaining steps skipped
  C  truncated frame, idle timeout, then a good frame works (resync without chip select)
  D  REGSEQ while a previous one is running -> rejected (counted), first one unaffected

Run from the repo root:
    .venv/bin/python sim/test_spi_ctl.py
"""
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
LITEX_SETUP = REPO / "litex-setup"
for _p in ["litex", "migen"]:
    _cand = LITEX_SETUP / _p
    if _cand.is_dir() and str(_cand) not in sys.path:
        sys.path.insert(0, str(_cand))
sys.path.insert(0, str(REPO))

from migen import Module, Record                               # noqa: E402
from litex.gen.sim import run_simulation                       # noqa: E402
from litex.soc.interconnect import wishbone                    # noqa: E402

from gateware.spi_ctl import SPICtl, RS_WRITE, RS_READ, RS_WAIT, RS_DELAY, OP_REGSEQ, OP_RESULT  # noqa: E402

HALF = 6           # sys clocks per SCK half period
IDLE = 200


class DUT(Module):
    def __init__(self):
        self.pads = Record([("sck", 1), ("mosi", 1), ("miso", 1)])
        self.submodules.ctl = SPICtl(self.pads, idle_cycles=IDLE, fifo_depth=64, wait_cycles=300)
        self.submodules.sram = wishbone.SRAM(1024, bus=self.ctl.wb)


def step(kind, addr=0, value=0, mask=0):
    return struct.pack("<4I", kind, addr, value, mask)


def regseq(steps):
    return bytes([OP_REGSEQ, len(steps), 0, 0]) + b"".join(steps)


def run_case(script):
    dut = DUT()
    out = {}

    def master():
        p = dut.pads
        yield p.sck.eq(0)
        for _ in range(IDLE + 10):
            yield

        def xfer(tx):
            rx = []
            for b in tx:
                v = 0
                for bit in range(7, -1, -1):
                    yield p.mosi.eq((b >> bit) & 1)
                    for _ in range(HALF):
                        yield
                    v = (v << 1) | (yield p.miso)      # sample MISO at the rising edge
                    yield p.sck.eq(1)
                    for _ in range(HALF):
                        yield
                    yield p.sck.eq(0)
                rx.append(v)
            for _ in range(IDLE + 20):                 # end of frame: idle timeout
                yield
            return bytes(rx)

        def wait(n):
            for _ in range(n):
                yield

        yield from script(xfer, wait, out)
        out["seqs"] = (yield dut.ctl.seqs.status)
        out["rejected"] = (yield dut.ctl.rejected.status)

    run_simulation(dut, [master()])
    return out


def result(xfer, nreads):
    rx = yield from xfer(bytes([OP_RESULT]) + bytes(8 + 4 * nreads))
    status, nr = struct.unpack("<II", rx[1:9])
    vals = list(struct.unpack(f"<{min(nr, nreads)}I", rx[9:9 + 4 * min(nr, nreads)]))
    return status, nr, vals


def poll(xfer, wait, nreads, tries=20):
    for _ in range(tries):
        st, nr, vals = yield from result(xfer, nreads)
        if not st >> 31:
            return st, nr, vals
        yield from wait(200)
    return st, nr, vals


def main():
    fails = 0

    def case_a(xfer, wait, out):
        yield from xfer(regseq([step(RS_WRITE, 0x10, 0x12345678), step(RS_WRITE, 0x14, 0xCAFEBABE),
                                step(RS_READ, 0x10), step(RS_READ, 0x14),
                                step(RS_WAIT, 0x14, 0xBABE, 0xFFFF), step(RS_DELAY, 0, 40),
                                step(RS_READ, 0x10)]))
        out["r"] = yield from poll(xfer, wait, 3)
    o = run_case(case_a)
    st, nr, vals = o["r"]
    ok = (st & 0x7fff, st >> 30 & 1, nr, vals) == (7, 0, 3, [0x12345678, 0xCAFEBABE, 0x12345678])
    print(f"{'PASS' if ok else 'FAIL'}  A REGSEQ over SPI, results over MISO "
          f"(status {st:#x} nreads {nr} vals {[hex(v) for v in vals]})")
    fails += not ok

    def case_b(xfer, wait, out):
        yield from xfer(regseq([step(RS_WAIT, 0x10, 1, 0xFFFFFFFF), step(RS_WRITE, 0x18, 7),
                                step(RS_READ, 0x18)]))
        out["r"] = yield from poll(xfer, wait, 1)
    o = run_case(case_b)
    st, nr, vals = o["r"]
    ok = (st & 0x7fff, st >> 30 & 1, nr) == (0, 1, 0)
    print(f"{'PASS' if ok else 'FAIL'}  B WAIT timeout -> error, rest skipped (status {st:#x} nreads {nr})")
    fails += not ok

    def case_c(xfer, wait, out):
        full = regseq([step(RS_WRITE, 0x20, 0xA5A5A5A5), step(RS_READ, 0x20)])
        yield from xfer(full[:11])                      # truncated mid-step
        yield from xfer(regseq([step(RS_WRITE, 0x24, 0x0BADF00D), step(RS_READ, 0x24)]))
        out["r"] = yield from poll(xfer, wait, 1)
    o = run_case(case_c)
    st, nr, vals = o["r"]
    ok = (st >> 30 & 1, nr, vals) == (0, 1, [0x0BADF00D])
    print(f"{'PASS' if ok else 'FAIL'}  C truncated frame resyncs on idle (status {st:#x} vals {[hex(v) for v in vals]})")
    fails += not ok

    def case_d(xfer, wait, out):
        yield from xfer(regseq([step(RS_DELAY, 0, 5000), step(RS_WRITE, 0x30, 0x11), step(RS_READ, 0x30)]))
        yield from xfer(regseq([step(RS_WRITE, 0x30, 0x22)]))          # while busy
        out["r"] = yield from poll(xfer, wait, 1, tries=60)
    o = run_case(case_d)
    st, nr, vals = o["r"]
    ok = (o["seqs"], o["rejected"], nr, vals) == (1, 1, 1, [0x11])
    print(f"{'PASS' if ok else 'FAIL'}  D second REGSEQ rejected while busy "
          f"(seqs {o['seqs']} rejected {o['rejected']} vals {[hex(v) for v in vals]})")
    fails += not ok

    print(f"{4 - fails}/4 passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
