#!/usr/bin/env python3
# Cross-clock FIFO self-test SoC for the Wukong under openXC7 (companion to
# bram_bist.py). Producer runs in the FIFO's write clock, consumer/checker in
# its read clock; control and results cross to sys via synchronizers and are
# only sampled when quiescent. Host side: tools/bram_bist_run.py (same CSRs).
import wukong_openxc7  # noqa: F401  (applies the openXC7 workarounds)

from migen import *
from migen.genlib import fifo as mfifo
from migen.genlib.cdc import MultiReg, PulseSynchronizer

from litex.gen import LiteXModule
from litex.soc.interconnect.csr import CSR, CSRStorage, CSRStatus
from litex_boards.targets import qmtech_wukong as target


def lfsr_next(s):
    return Mux(s[0], (s >> 1) ^ 0x80200003, s >> 1)


def pattern(s, width):
    chunks = []
    for k in range((width + 31) // 32):
        r = (5 * k) % 32
        rot = Cat(s[r:], s[:r]) if r else s
        chunks.append(rot ^ ((0x9E3779B9 * (k + 1)) & 0xffffffff))
    return Cat(*chunks)[:width]


class AsyncFIFOBist(LiteXModule):
    def __init__(self, make_fifo, width, wd, rd):
        self.start    = CSR()
        self.count    = CSRStorage(32, reset=1 << 20)
        self.vthr     = CSRStorage(2)
        self.rthr     = CSRStorage(2)
        self.done     = CSRStatus()
        self.errors   = CSRStatus(32)
        self.received = CSRStatus(32)
        self.bad_idx  = CSRStatus(32)
        self.bad_got  = CSRStatus(32)
        self.bad_exp  = CSRStatus(32)

        # # #

        fifo = ClockDomainsRenamer({"write": wd, "read": rd})(make_fifo())
        self.fifo = fifo
        wsync, rsync = getattr(self.sync, wd), getattr(self.sync, rd)

        # Control into each domain (quasi-static except the start pulse).
        self.ps_w = PulseSynchronizer("sys", wd)
        self.ps_r = PulseSynchronizer("sys", rd)
        self.comb += [self.ps_w.i.eq(self.start.re), self.ps_r.i.eq(self.start.re)]
        count_w, count_r = Signal(32), Signal(32)
        vthr, rthr = Signal(2), Signal(2)
        self.specials += [
            MultiReg(self.count.storage, count_w, wd),
            MultiReg(self.count.storage, count_r, rd),
            MultiReg(self.vthr.storage, vthr, wd),
            MultiReg(self.rthr.storage, rthr, rd),
        ]

        # Producer (write clock).
        wrun, sent = Signal(), Signal(32)
        ps, wrnd = Signal(32, reset=1), Signal(32, reset=0xACE1ACE1)
        self.comb += [
            fifo.din.eq(pattern(ps, width)),
            fifo.we.eq(wrun & (sent != count_w) & (wrnd[0:2] >= vthr)),
        ]
        wsync += [
            wrnd.eq(lfsr_next(wrnd)),
            # Completion must not override a start in the same cycle (sent
            # still equals count from the previous run when start arrives).
            If(self.ps_w.o,
                wrun.eq(1), sent.eq(0), ps.eq(1),
            ).Else(
                If(fifo.we & fifo.writable,
                    sent.eq(sent + 1), ps.eq(lfsr_next(ps)),
                ),
                If(sent == count_w, wrun.eq(0)),
            ),
        ]

        # Consumer/checker (read clock). FIFO data waits until the consumer's
        # own start pulse arrives, so the two start pulses cannot race.
        rrun, recv, errs = Signal(), Signal(32), Signal(32)
        cs, rrnd = Signal(32, reset=1), Signal(32, reset=0x1234ABCD)
        bad_idx, bad_got, bad_exp = Signal(32), Signal(32), Signal(32)
        exp = Signal(width)
        self.comb += [
            exp.eq(pattern(cs, width)),
            fifo.re.eq(rrun & (rrnd[8:10] >= rthr)),
        ]
        rsync += [
            rrnd.eq(lfsr_next(rrnd)),
            If(self.ps_r.o,
                rrun.eq(1), recv.eq(0), errs.eq(0), cs.eq(1),
                bad_idx.eq(0xffffffff), bad_got.eq(0), bad_exp.eq(0),
            ).Else(
                If(fifo.re & fifo.readable,
                    recv.eq(recv + 1), cs.eq(lfsr_next(cs)),
                    If(fifo.dout != exp,
                        errs.eq(errs + 1),
                        If(errs == 0,
                            bad_idx.eq(recv), bad_got.eq(fifo.dout[:32]),
                            bad_exp.eq(exp[:32]),
                        ),
                    ),
                ),
                If(recv == count_r, rrun.eq(0)),
            ),
        ]

        # Results back to sys; read by the host only once done.
        done_r = Signal()
        self.comb += done_r.eq(~rrun & (recv == count_r))
        self.specials += [
            MultiReg(done_r, self.done.status),
            MultiReg(errs, self.errors.status),
            MultiReg(recv, self.received.status),
            MultiReg(bad_idx, self.bad_idx.status),
            MultiReg(bad_got, self.bad_got.status),
            MultiReg(bad_exp, self.bad_exp.status),
        ]


# Domain pairs (write -> read): sys is 100 MHz.
PAIRS = {"s2c75": ("sys", "c75"), "s2c150": ("sys", "c150"), "c120s": ("c120", "sys")}
CONFIGS = {}
for tag, (wd, rd) in PAIRS.items():
    for w in (8, 18, 36, 42, 72, 128):
        CONFIGS[f"abuf{tag}_w{w}_d512"] = (lambda w=w: mfifo.AsyncFIFOBuffered(w, 512), w, wd, rd)
    for w in (36, 72):
        CONFIGS[f"alut{tag}_w{w}_d16"] = (lambda w=w: mfifo.AsyncFIFO(w, 16), w, wd, rd)


_init = target.BaseSoC.__init__

def _init_with_bists(self, *args, **kwargs):
    _init(self, *args, **kwargs)
    pll = self.crg.pll
    for name, freq in (("c75", 75e6), ("c120", 120e6), ("c150", 150e6)):
        cd = ClockDomain(name)
        setattr(self.crg, f"cd_{name}", cd)
        pll.create_clkout(cd, freq)
    for name, (make, w, wd, rd) in CONFIGS.items():
        setattr(self, f"bist_{name}", AsyncFIFOBist(make, w, wd, rd))

target.BaseSoC.__init__ = _init_with_bists

if __name__ == "__main__":
    target.main()
