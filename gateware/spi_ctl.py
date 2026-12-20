"""SPICtl: out-of-band control plane over SPI (FPGA = slave), with its own REGSEQ engine.

The SBC (SPI master, mode 0, MSB first, <= ~10 MHz) queues register-step sequences and
reads results back; the engine runs them on the SoC bus through its own wishbone master,
so slow control (DDC/CI via the hardware I2C core, etc.) never blocks the network data
path (NetDisplayRx).

No chip select is wired, so frames are self-delimiting and an idle timeout (no SCK edge
for `idle_cycles` sys clocks) resynchronises:

  REGSEQ frame  : 0xA5, n, 0, 0, then n steps of 16 bytes (little-endian u32 x4):
                    kind (1 WRITE, 2 READ, 3 WAIT, 4 DELAY), addr (byte), value, mask
                  -- same step semantics as NetDisplayRx op 5. Rejected (counted) while a
                  previous sequence is still running. Bytes after the n-th step are ignored
                  until the line goes idle.
  RESULT frame  : 0x5A, then the FPGA shifts out (bytes 1..): u32 status, u32 nreads,
                  nreads x u32 read values (little-endian). status: bits 0-14 steps done,
                  bit 30 error (WAIT timeout / bad kind / step FIFO overflow), bit 31 busy.

SCK/MOSI are oversampled with the sys clock (2-FF synchronisers); MISO changes right
after each detected rising edge (the master samples it at the next rising edge), which
limits SCK to roughly sys/10.
"""
from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.fsm import FSM, NextState, NextValue

from litex.gen import LiteXModule
from litex.soc.interconnect import stream, wishbone
from litex.soc.interconnect.csr import AutoCSR, CSRStatus

OP_REGSEQ, OP_RESULT = 0xA5, 0x5A
RS_WRITE, RS_READ, RS_WAIT, RS_DELAY = 1, 2, 3, 4
MAX_READS = 32


class RegSeqEngine(LiteXModule):
    """Runs a stream of 4-word steps (kind, addr, value, mask) on a wishbone master.
    start: pulse to clear results before a new sequence. Results: rbuf/nreads/done/err."""
    def __init__(self, wait_cycles=1 << 21):
        self.sink  = stream.Endpoint([("data", 32)])
        self.wb    = wb = wishbone.Interface(data_width=32, adr_width=30, addressing="word")
        self.start = Signal()
        self.rbuf   = Array(Signal(32, name=f"rbuf{i}") for i in range(MAX_READS))
        self.nreads = Signal(6)
        self.done   = Signal(15)
        self.err    = Signal()
        self.set_err = Signal()                 # external error (e.g. overflow)
        self.busy   = Signal()

        st = [Signal(32, name=f"st{i}") for i in range(4)]
        i  = Signal(2)
        tmo = Signal(32)
        self.comb += [wb.adr.eq(st[1][2:32]), wb.sel.eq(0b1111), wb.dat_w.eq(st[2])]

        self.fsm = fsm = FSM(reset_state="FETCH")
        self.comb += self.busy.eq(~fsm.ongoing("FETCH") | self.sink.valid)
        self.sync += [
            # start: clear results and drop any partial step left by a truncated frame
            # (start is only issued while idle, so no NextValue(i) can coincide)
            If(self.start, self.nreads.eq(0), self.done.eq(0), self.err.eq(0), i.eq(0)),
            If(self.set_err, self.err.eq(1)),
        ]
        step_done = [NextValue(self.done, self.done + 1), NextState("FETCH")]
        fsm.act("FETCH",
            self.sink.ready.eq(1),
            If(self.sink.valid,
                NextValue(st[0], st[1]), NextValue(st[1], st[2]),
                NextValue(st[2], st[3]), NextValue(st[3], self.sink.data),
                NextValue(i, i + 1),
                If(i == 3, NextValue(tmo, 0), NextState("EXEC")),
            )
        )
        fsm.act("EXEC",
            If(self.err,                          # after an error, swallow remaining steps
                NextState("FETCH"),
            ).Else(
                Case(st[0][0:8], {
                    RS_WRITE: NextState("BUS_W"),
                    RS_READ:  NextState("BUS_R"),
                    RS_WAIT:  NextState("BUS_R"),
                    RS_DELAY: NextState("DELAY"),
                    "default": [NextValue(self.err, 1), NextState("FETCH")],
                })
            )
        )
        fsm.act("BUS_W",
            wb.cyc.eq(1), wb.stb.eq(1), wb.we.eq(1),
            If(wb.ack, *step_done),
        )
        fsm.act("BUS_R",
            wb.cyc.eq(1), wb.stb.eq(1),
            If(wb.ack,
                If(st[0][0:8] == RS_READ,
                    If(self.nreads < MAX_READS,
                        NextValue(self.rbuf[self.nreads[:5]], wb.dat_r),
                        NextValue(self.nreads, self.nreads + 1),
                    ),
                    *step_done,
                ).Elif((wb.dat_r & st[3]) == st[2],
                    *step_done,
                ).Elif(tmo >= wait_cycles,
                    NextValue(self.err, 1), NextState("FETCH"),
                ).Else(
                    NextState("GAP"),
                )
            )
        )
        fsm.act("GAP",
            NextValue(tmo, tmo + 8),
            NextState("BUS_R"),
        )
        fsm.act("DELAY",
            NextValue(tmo, tmo + 1),
            If(tmo >= st[2], *step_done),
        )


class SPICtl(LiteXModule, AutoCSR):
    def __init__(self, pads, idle_cycles=2000, fifo_depth=256, wait_cycles=1 << 21):
        self.frames   = CSRStatus(32, description="SPI frames started.")
        self.seqs     = CSRStatus(32, description="REGSEQ frames accepted.")
        self.rejected = CSRStatus(32, description="REGSEQ frames rejected (engine busy).")
        self.overflow = CSRStatus(32, description="Steps lost to a full step FIFO.")

        self.engine = eng = RegSeqEngine(wait_cycles)
        self.wb = eng.wb
        self.fifo = fifo = stream.SyncFIFO([("data", 32)], fifo_depth, buffered=True)
        self.comb += fifo.source.connect(eng.sink)

        # ---- pin sampling ---------------------------------------------------------
        sck, mosi = Signal(), Signal()
        self.specials += [MultiReg(pads.sck, sck), MultiReg(pads.mosi, mosi)]
        sck_d = Signal()
        rise = Signal()
        self.sync += sck_d.eq(sck)
        self.comb += rise.eq(sck & ~sck_d)

        idle = Signal(max=idle_cycles + 1)
        in_frame = Signal()
        frame_start = Signal()
        self.comb += frame_start.eq(rise & ~in_frame)
        self.sync += [
            If(rise, idle.eq(0), in_frame.eq(1)
            ).Elif(idle == idle_cycles, in_frame.eq(0)
            ).Else(idle.eq(idle + 1)),
            If(frame_start, self.frames.status.eq(self.frames.status + 1)),
        ]

        # ---- bit level: shift in on rising edges, MISO updated right after ----------
        bitcnt = Signal(3)
        sin = Signal(8)
        sout = Signal(8)
        byte_valid = Signal()
        byte = Signal(8)
        next_out = Signal(8)                     # byte to shift out next (from the parser)
        self.comb += [
            byte.eq(Cat(mosi, sin[0:7])),
            pads.miso.eq(sout[7]),
        ]
        self.sync += [
            If(rise,
                sin.eq(Cat(mosi, sin[0:7])),
                bitcnt.eq(Mux(frame_start, 1, bitcnt + 1)),
                If(frame_start,
                    sout.eq(0),                  # nothing to say during the opcode byte
                ).Elif(bitcnt == 7,
                    sout.eq(next_out),           # first bit of the next byte goes out now
                ).Else(
                    sout.eq(Cat(C(0, 1), sout[0:7])),
                ),
            ),
            If(~in_frame & ~rise, bitcnt.eq(0)),   # (the first edge of a frame counts as bit 1)
        ]
        # byte complete: the 8th rising edge of a byte (frame_start counts as bit 1)
        self.comb += byte_valid.eq(rise & (bitcnt == 7) & ~frame_start)

        # ---- byte level: frame parser ------------------------------------------------
        idx = Signal(16)                         # byte index within the frame
        op = Signal(8)
        nsteps = Signal(8)
        word = Signal(32)
        wbytes = Signal(2)
        steps_left = Signal(10)
        accepting = Signal()

        # result bytes for RESULT frames: byte k (k >= 0 after the opcode) of
        # [status, nreads, rbuf...]
        status = Signal(32)
        self.comb += status.eq(Cat(eng.done, C(0, 15), eng.err, eng.busy))
        ridx = Signal(16)                        # result byte index of the byte to send next
        rword = Signal(32)
        self.comb += Case(ridx[2:8], dict(
            [(0, rword.eq(status)), (1, rword.eq(eng.nreads))] +
            [(2 + k, rword.eq(eng.rbuf[k])) for k in range(MAX_READS)] +
            [("default", rword.eq(0))]))
        rbyte = Signal(8)
        self.comb += Case(ridx[0:2], {k: rbyte.eq(rword[8*k:8*k+8]) for k in range(4)})
        # The opcode register updates on the same edge the first reply byte must be loaded,
        # so decide from the incoming byte while idx == 0.
        is_result = Signal()
        self.comb += [
            is_result.eq(Mux(idx == 0, byte == OP_RESULT, op == OP_RESULT)),
            next_out.eq(Mux(is_result, rbyte, 0)),
        ]
        self.sync += [
            fifo.sink.valid.eq(0),
            eng.start.eq(0),
            eng.set_err.eq(0),
            If(frame_start,
                idx.eq(0), op.eq(0), accepting.eq(0), ridx.eq(0),
            ),
            If(byte_valid,
                idx.eq(idx + 1),
                If(idx == 0,
                    op.eq(byte),
                    ridx.eq(1),                  # result byte 0 is being loaded now
                    If(byte == OP_REGSEQ,
                        If(eng.busy,
                            self.rejected.status.eq(self.rejected.status + 1),
                        ).Else(
                            accepting.eq(1),
                            eng.start.eq(1),
                            self.seqs.status.eq(self.seqs.status + 1),
                        )
                    ),
                ).Elif(op == OP_RESULT,
                    ridx.eq(ridx + 1),
                ).Elif(accepting,
                    If(idx == 1,
                        nsteps.eq(byte), steps_left.eq(byte << 2),   # words to come
                        If(byte == 0, accepting.eq(0)),
                    ).Elif(idx >= 4,
                        word.eq(Cat(word[8:32], byte)),
                        wbytes.eq(wbytes + 1),
                        If(wbytes == 3,
                            If(fifo.sink.ready,
                                fifo.sink.valid.eq(1),
                            ).Else(
                                self.overflow.status.eq(self.overflow.status + 1),
                                eng.set_err.eq(1),
                            ),
                            steps_left.eq(steps_left - 1),
                            If(steps_left == 1, accepting.eq(0)),
                        ),
                    ),
                ),
            ),
            If(frame_start, wbytes.eq(0)),
        ]
        # fifo.sink.data must be the completed word at the cycle valid is high: valid is
        # registered one cycle after the 4th byte, when `word` already holds it.
        self.comb += fifo.sink.data.eq(word)
