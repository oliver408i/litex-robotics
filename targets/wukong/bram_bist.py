#!/usr/bin/env python3
# Block-RAM self-test SoC for the Wukong under openXC7.
#
# Etherbone wedged with a 256-deep record FIFO (block RAM) but worked at 64 deep
# (LUT RAM). This SoC puts many migen FIFOs -- the classes LiteX/LiteEth/LiteDRAM
# actually use -- through an in-fabric BIST so the host only reads results:
# each FIFO is fed an LFSR-derived pattern under random valid/ready pressure
# and its output is checked in hardware. Run with the same args as the Wukong
# target; results via tools/bram_bist_run.py over Etherbone.
import wukong_openxc7  # noqa: F401  (applies the openXC7 workarounds)

from migen import *
from migen.genlib import fifo as mfifo
from migen.genlib.resetsync import AsyncResetSynchronizer  # noqa: F401

from litex.gen import LiteXModule
from litex.soc.interconnect.csr import CSR, CSRStorage, CSRStatus
from litex_boards.targets import qmtech_wukong as target


def lfsr_next(s):
    # Galois LFSR, x^32 + x^22 + x^2 + x + 1.
    return Mux(s[0], (s >> 1) ^ 0x80200003, s >> 1)


def pattern(s, width):
    chunks = []
    for k in range((width + 31) // 32):
        r = (5 * k) % 32
        rot = Cat(s[r:], s[:r]) if r else s
        chunks.append(rot ^ ((0x9E3779B9 * (k + 1)) & 0xffffffff))
    return Cat(*chunks)[:width]


class FIFOBist(LiteXModule):
    def __init__(self, make_fifo, width, fwft=True):
        self.start    = CSR()
        self.count    = CSRStorage(32, reset=1 << 20)
        self.vthr     = CSRStorage(2)   # producer valid when rand2 >= vthr (0 = always)
        self.rthr     = CSRStorage(2)   # consumer ready when rand2 >= rthr
        self.done     = CSRStatus()
        self.errors   = CSRStatus(32)
        self.received = CSRStatus(32)
        self.bad_idx  = CSRStatus(32)
        self.bad_got  = CSRStatus(32)
        self.bad_exp  = CSRStatus(32)

        # # #

        fifo = ResetInserter()(make_fifo())
        self.fifo = fifo
        self.comb += fifo.reset.eq(self.start.re)

        running = Signal()
        sent    = Signal(32)
        recv    = Signal(32)
        errs    = Signal(32)
        ps      = Signal(32, reset=1)
        cs      = Signal(32, reset=1)
        rnd     = Signal(32, reset=0xACE1ACE1)
        exp     = Signal(width)
        self.comb += exp.eq(pattern(cs, width))

        check = Signal()
        if fwft:
            self.comb += check.eq(fifo.re & fifo.readable)
        else:
            self.sync += check.eq(fifo.re & fifo.readable & ~self.start.re)

        self.sync += rnd.eq(lfsr_next(rnd))
        valid_ok = Signal()
        ready_ok = Signal()
        self.comb += [
            valid_ok.eq(rnd[0:2] >= self.vthr.storage),
            ready_ok.eq(rnd[8:10] >= self.rthr.storage),
            fifo.din.eq(pattern(ps, width)),
            fifo.we.eq(running & (sent != self.count.storage) & valid_ok),
            fifo.re.eq(running & ready_ok),
        ]
        self.sync += [
            If(self.start.re,
                running.eq(1), sent.eq(0), recv.eq(0), errs.eq(0),
                ps.eq(1), cs.eq(1),
                self.bad_idx.status.eq(0xffffffff),
                self.bad_got.status.eq(0), self.bad_exp.status.eq(0),
            ).Else(
                If(fifo.we & fifo.writable,
                    sent.eq(sent + 1), ps.eq(lfsr_next(ps)),
                ),
                # fwft: dout is the head while readable. Otherwise dout is
                # registered and valid the cycle after re & readable.
                If(check,
                    recv.eq(recv + 1), cs.eq(lfsr_next(cs)),
                    If(fifo.dout != exp,
                        errs.eq(errs + 1),
                        If(errs == 0,
                            self.bad_idx.status.eq(recv),
                            self.bad_got.status.eq(fifo.dout[:32]),
                            self.bad_exp.status.eq(exp[:32]),
                        ),
                    ),
                ),
                If(recv == self.count.storage, running.eq(0)),
            )
        ]
        self.comb += [
            self.done.status.eq(~running & (recv == self.count.storage)),
            self.errors.status.eq(errs),
            self.received.status.eq(recv),
        ]


# name -> (fifo factory, width). "fwft" = migen SyncFIFO default (async read,
# LUT RAM); "sync" = SyncFIFO(fwft=False) (registered read with re -- the shape
# the Etherbone record FIFO synthesized to); "buf" = SyncFIFOBuffered.
CONFIGS = {}
for w, d in [(8, 256), (18, 256), (32, 256), (36, 256), (42, 256), (64, 256),
             (70, 256), (72, 256), (128, 256),
             (32, 512), (36, 512), (72, 512), (18, 1024), (36, 1024),
             (9, 2048), (18, 2048), (8, 4096)]:
    CONFIGS[f"sync_w{w}_d{d}"] = (lambda w=w, d=d: mfifo.SyncFIFO(w, d, fwft=False), w, False)
    CONFIGS[f"buf_w{w}_d{d}"]  = (lambda w=w, d=d: mfifo.SyncFIFOBuffered(w, d), w, True)
for w in (42, 70):
    CONFIGS[f"fwft_w{w}_d64"] = (lambda w=w: mfifo.SyncFIFO(w, 64, fwft=True), w, True)


_init = target.BaseSoC.__init__

def _init_with_bists(self, *args, **kwargs):
    _init(self, *args, **kwargs)
    for name, (make, w, fwft) in CONFIGS.items():
        setattr(self, f"bist_{name}", FIFOBist(make, w, fwft))

target.BaseSoC.__init__ = _init_with_bists

if __name__ == "__main__":
    target.main()
