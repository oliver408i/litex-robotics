"""DAU: Display Acceleration Unit -- a 2D blitter for LVGL on a LiteDRAM framebuffer.

Successor to LCDEngine's DMA side for the HDMI/DDR3 boards (Wukong). What it keeps
from LCDEngine:
  - the op queue: CSRs latch into a single queue slot on op.start, the active op runs
    from its own copy, so firmware can stage the next op while one is running
    (status.busy / status.can_accept, same meaning as LCDEngine);
  - strided rectangle addressing (start address, row length, stride, row count);
  - the op-done EventManager pulse.
What is new: it reads and writes DRAM through LiteDRAM native ports (one 128-bit
word = 4 XRGB8888 pixels per access, many reads in flight) instead of a 32-bit
Wishbone master, and it has a per-pixel blend pipeline.

Ops (op.kind). Destination is always XRGB8888 (alpha byte written as 0xFF):
  FILL        dst = color
  FILL_OPA    dst = mix(color, dst, opa)
  FILL_MASK   dst = mix(color, dst, mask*opa/255)    mask = A8 (text glyphs, AA edges)
  COPY        dst = src                              src = XRGB/ARGB8888
  BLEND_ARGB  dst = mix(src.rgb, dst, src.a*opa/255)
  BLEND_OPA   dst = mix(src.rgb, dst, opa)
These are the shapes of LVGL's software-blend entry points
(LV_DRAW_SW_COLOR_BLEND_TO_XRGB8888[_WITH_OPA|_WITH_MASK|_MIX_MASK_OPA],
LV_DRAW_SW_XRGB8888/ARGB8888_BLEND_NORMAL_TO_XRGB8888[_WITH_OPA]), which firmware
hooks via LV_USE_DRAW_SW_ASM = LV_DRAW_SW_ASM_CUSTOM.

mix(f, b, a) = (f*a + b*(255-a)) / 255 per channel, with x/255 computed as
(x + 1 + (x >> 8)) >> 8 (exact for a = 0 and a = 255).

Throughput: one pixel per sys cycle through the pipeline; memory side moves 4 pixels
per DRAM word. Partial words at row edges are written with byte enables, so any
x offset / width / stride works (32-bit pixels must be 4-byte aligned, masks are
byte-addressed).

Coherency is firmware's job (no coherent DMA): cbo.clean the source and destination
rows before op.start, cbo.inval the destination rows after done. Overlapping src/dst
(COPY within one buffer) is only correct when dst is at a lower address than src.

Addresses are CPU byte addresses inside main_ram; the engine uses the low bits
(dram size must be a power of two and main_ram aligned to it, true for LiteX SoCs).
"""
from migen import *
from migen.genlib.fsm import FSM, NextState, NextValue

from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import AutoCSR, CSRStorage, CSRStatus, CSRField
from litex.soc.interconnect.csr_eventmanager import EventManager, EventSourcePulse

from litedram.frontend.dma import LiteDRAMDMAReader

KIND_IDLE       = 0
KIND_FILL       = 1
KIND_FILL_OPA   = 2
KIND_FILL_MASK  = 3
KIND_COPY       = 4
KIND_BLEND_ARGB = 5
KIND_BLEND_OPA  = 6

# Alpha sources.
ASEL_FULL = 0   # alpha = 255 (no blend)
ASEL_OPA  = 1   # alpha = opa
ASEL_MASK = 2   # alpha = mask * opa / 255
ASEL_SRCA = 3   # alpha = src.a * opa / 255


def div255(x):
    """x / 255 for 0 <= x <= 255*255."""
    return (x + 1 + (x >> 8)) >> 8


class _Rect2DReader(LiteXModule):
    """Read a strided 2D array of elements (1 or 4 bytes) and stream them out in order.

    Address side and data side walk the same rows independently (DRAM returns reads
    in order), so no per-word metadata has to travel with the requests. Each row is
    fetched as its own run of words, even if neighbouring rows share a word.
    """
    def __init__(self, port, fifo_depth=32):
        dw = port.data_width              # 128 on 16-bit DDR3
        nbytes = dw // 8
        lw = log2_int(nbytes)             # byte-offset bits within a word
        aw = port.address_width

        # Op parameters (stable while running).
        self.start     = Signal()         # pulse
        self.addr      = Signal(32)       # byte address of first element
        self.stride    = Signal(32)       # bytes between row starts
        self.width     = Signal(16)       # elements per row
        self.height    = Signal(16)       # rows
        self.esize4    = Signal()         # 1: 32-bit elements, 0: 8-bit
        self.source    = stream.Endpoint([("data", 32)])

        self.dma = dma = LiteDRAMDMAReader(port, fifo_depth=fifo_depth, fifo_buffered=False)

        row_bytes = Signal(18)
        self.comb += row_bytes.eq(Mux(self.esize4, self.width << 2, self.width))

        # ---- Address side ----
        a_row   = Signal(32)
        a_rows  = Signal(16)
        a_word  = Signal(aw)
        a_end   = Signal(aw)
        a_fsm = FSM(reset_state="IDLE")
        self.submodules += a_fsm
        a_fsm.act("IDLE",
            If(self.start,
                NextValue(a_row,  self.addr),
                NextValue(a_rows, self.height),
                NextState("ROW"),
            )
        )
        a_fsm.act("ROW",
            NextValue(a_word, a_row[lw:lw+aw]),
            NextValue(a_end, (a_row + row_bytes - 1)[lw:lw+aw]),
            If(a_rows == 0, NextState("IDLE")).Else(NextState("ISSUE")),
        )
        a_fsm.act("ISSUE",
            dma.sink.valid.eq(1),
            dma.sink.address.eq(a_word),
            If(dma.sink.ready,
                NextValue(a_word, a_word + 1),
                If(a_word == a_end,
                    NextValue(a_row,  a_row + self.stride),
                    NextValue(a_rows, a_rows - 1),
                    NextState("ROW"),
                )
            )
        )

        # ---- Data side (unpacker) ----
        d_row   = Signal(32)
        d_rows  = Signal(16)
        d_idx   = Signal(lw)              # element index within word (bytes if 8-bit)
        d_left  = Signal(16)              # elements left in this row
        d_act   = Signal()

        nxt_row = Signal(32)
        self.comb += nxt_row.eq(d_row + self.stride)

        word = dma.source.data
        e32 = Signal(32)
        e8  = Signal(8)
        self.comb += [
            e32.eq(Array(word[32*i:32*i+32] for i in range(nbytes//4))[d_idx[2:lw]]),
            e8.eq(Array(word[8*i:8*i+8] for i in range(nbytes))[d_idx]),
        ]
        last_in_word = Signal()
        self.comb += last_in_word.eq(Mux(self.esize4,
                                         d_idx[2:lw] == (2**(lw-2) - 1),
                                         d_idx == (nbytes - 1)))
        self.comb += [
            self.source.valid.eq(d_act & dma.source.valid),
            self.source.data.eq(Mux(self.esize4, e32, e8)),
        ]
        row_end = Signal()
        self.comb += row_end.eq(d_left == 1)
        self.sync += [
            If(self.start,
                d_act.eq((self.width != 0) & (self.height != 0)),
                d_row.eq(self.addr),
                d_rows.eq(self.height),
                d_idx.eq(self.addr[0:lw]),
                d_left.eq(self.width),
            ).Elif(self.source.valid & self.source.ready,
                If(row_end,
                    d_row.eq(nxt_row),
                    d_rows.eq(d_rows - 1),
                    d_idx.eq(nxt_row[0:lw]),
                    d_left.eq(self.width),
                    If(d_rows == 1, d_act.eq(0)),
                ).Else(
                    d_left.eq(d_left - 1),
                    d_idx.eq(d_idx + Mux(self.esize4, 4, 1)),
                )
            )
        ]
        self.comb += dma.source.ready.eq(self.source.valid & self.source.ready &
                                         (last_in_word | row_end))


class _Rect2DWriter(LiteXModule):
    """Pack a stream of 32-bit pixels into DRAM words over a strided 2D destination,
    with byte enables for partial words at row edges."""
    def __init__(self, port, fifo_depth=16):
        dw = port.data_width
        nbytes = dw // 8
        lw = log2_int(nbytes)
        ppw = nbytes // 4                 # pixels per word
        aw = port.address_width

        self.start  = Signal()
        self.addr   = Signal(32)
        self.stride = Signal(32)
        self.width  = Signal(16)
        self.height = Signal(16)
        self.sink   = stream.Endpoint([("data", 32)])
        self.idle   = Signal()            # all pixels packed and handed to the DRAM

        # cmd / wdata decoupling, as LiteDRAMDMAWriter but carrying the byte enables.
        fifo = stream.SyncFIFO([("data", dw), ("we", nbytes)], fifo_depth, buffered=False)
        self.submodules.fifo = fifo
        w_valid = Signal()
        w_ready = Signal()
        w_addr  = Signal(aw)
        w_data  = Signal(dw)
        w_we    = Signal(nbytes)
        # Word queue between the packer and the DRAM port: the packer's (and so the DAU
        # pipeline's) ready depends only on this queue's registered level, never
        # combinationally on the crossbar's cmd.ready. (Hardware 2026-12-04: a 1-px-wide
        # column, one DRAM row miss per pixel, left the writer done with 29 rows still in
        # the input join -- a pixel duplicated at this handshake under overclock.)
        self.wq = wq = stream.SyncFIFO([("addr", aw), ("data", dw), ("we", nbytes)], 4, buffered=True)
        self.comb += [
            wq.sink.valid.eq(w_valid),
            wq.sink.addr.eq(w_addr),
            wq.sink.data.eq(w_data),
            wq.sink.we.eq(w_we),
            w_ready.eq(wq.sink.ready),
            port.cmd.we.eq(1),
            port.cmd.addr.eq(wq.source.addr),
            port.cmd.valid.eq(wq.source.valid & fifo.sink.ready),
            wq.source.ready.eq(fifo.sink.ready & port.cmd.ready),
            fifo.sink.valid.eq(wq.source.valid & port.cmd.ready),
            fifo.sink.data.eq(wq.source.data),
            fifo.sink.we.eq(wq.source.we),
            port.wdata.valid.eq(fifo.source.valid),
            port.wdata.data.eq(fifo.source.data),
            port.wdata.we.eq(fifo.source.we),
            fifo.source.ready.eq(port.wdata.ready),
        ]

        row   = Signal(32)
        rows  = Signal(16)
        left  = Signal(16)
        idx   = Signal(max=ppw)
        waddr = Signal(aw)
        buf   = Array(Signal(32) for _ in range(ppw))
        bwe   = Signal(ppw)
        act   = Signal()

        nxt_row = Signal(32)
        self.comb += nxt_row.eq(row + self.stride)

        # Word as it would be emitted with the current pixel merged in.
        merged = [Signal(32) for _ in range(ppw)]
        mwe = Signal(ppw)
        for i in range(ppw):
            self.comb += merged[i].eq(Mux(idx == i, self.sink.data, buf[i]))
        self.comb += mwe.eq(bwe | (C(1, ppw) << idx))
        self.comb += [
            w_addr.eq(waddr),
            w_data.eq(Cat(*merged)),
            w_we.eq(Cat(*[Replicate(mwe[i], 4) for i in range(ppw)])),
        ]
        row_end = Signal()
        emit = Signal()
        self.comb += [
            row_end.eq(left == 1),
            emit.eq(act & self.sink.valid & ((idx == ppw - 1) | row_end)),
            w_valid.eq(emit),
            self.sink.ready.eq(act & (~emit | w_ready)),
        ]
        self.sync += [
            If(self.start,
                act.eq((self.width != 0) & (self.height != 0)),
                row.eq(self.addr),
                rows.eq(self.height),
                left.eq(self.width),
                idx.eq(self.addr[2:lw]),
                waddr.eq(self.addr[lw:lw+aw]),
                bwe.eq(0),
            ).Elif(self.sink.valid & self.sink.ready,
                buf[idx].eq(self.sink.data),
                If(emit,
                    bwe.eq(0),
                    If(row_end,
                        row.eq(nxt_row),
                        rows.eq(rows - 1),
                        left.eq(self.width),
                        idx.eq(nxt_row[2:lw]),
                        waddr.eq(nxt_row[lw:lw+aw]),
                        If(rows == 1, act.eq(0)),
                    ).Else(
                        left.eq(left - 1),
                        idx.eq(0),
                        waddr.eq(waddr + 1),
                    )
                ).Else(
                    bwe.eq(mwe),
                    left.eq(left - 1),
                    idx.eq(idx + 1),
                )
            )
        ]
        self.comb += self.idle.eq(~act & ~wq.source.valid & ~fifo.source.valid)


# One DAU op, as the op queue holds it and the command stream port takes it.
# tag: the op came from the command stream port (DAU.cmd_done pulses when it completes).
CMD_LAYOUT = [("kind", 3), ("dst_addr", 32), ("dst_stride", 32), ("src_addr", 32),
              ("src_stride", 32), ("size", 32), ("color", 32), ("opa", 8), ("tag", 1)]


class DAU(LiteXModule, AutoCSR):
    """Display Acceleration Unit. `rd_a`/`rd_b`/`wr` are LiteDRAM native ports
    (crossbar.get_port(mode="read"/"read"/"write")) of the same data width."""
    def __init__(self, rd_a, rd_b, wr):
        # ---- CSRs ---------------------------------------------------------
        self.dst_addr   = CSRStorage(32, description="Destination byte address (first pixel), 4-byte aligned.")
        self.dst_stride = CSRStorage(32, description="Destination bytes between rows.")
        self.src_addr   = CSRStorage(32, description="Source (image or A8 mask) byte address.")
        self.src_stride = CSRStorage(32, description="Source bytes between rows.")
        self.size       = CSRStorage(32, description="(height << 16) | width, in pixels.")
        self.color      = CSRStorage(32, description="Fill color, 0xXXRRGGBB.")
        self.opa        = CSRStorage(8, reset=255, description="Global opacity 0..255.")
        self.op = CSRStorage(fields=[
            CSRField("kind",  size=3, offset=0, description=
                     "1=FILL 2=FILL_OPA 3=FILL_MASK 4=COPY 5=BLEND_ARGB 6=BLEND_OPA."),
            CSRField("start", size=1, offset=8, pulse=True, description="Pulse to queue the op."),
        ])
        self.status = CSRStatus(fields=[
            CSRField("busy",       size=1, offset=0, description="Running or queued work."),
            CSRField("can_accept", size=1, offset=1, description="Queue slot free."),
        ])
        self.ops    = CSRStatus(32, description="Completed op count (free-running).")
        self.cycles = CSRStatus(32, description="Busy sys cycles (free-running).")

        self.ev = EventManager()
        self.ev.done = EventSourcePulse(description="Op completed.")
        self.ev.finalize()

        # ---- Op queue (from LCDEngine) -------------------------------------
        regs = CMD_LAYOUT
        live = {"tag": C(0, 1), "kind": self.op.fields.kind, "dst_addr": self.dst_addr.storage,
                "dst_stride": self.dst_stride.storage, "src_addr": self.src_addr.storage,
                "src_stride": self.src_stride.storage, "size": self.size.storage,
                "color": self.color.storage, "opa": self.opa.storage}
        q = {n: Signal(w, name="q_" + n) for n, w in regs}
        a = {n: Signal(w, name="a_" + n) for n, w in regs}
        q_valid   = Signal()
        q_load    = Signal()
        q_consume = Signal()
        # Command stream port (e.g. NetDisplayRx op 6): one record per op, same fields as
        # the CSRs. A CSR start is never lost: it stays pending (holding the stream off)
        # until the slot frees, and loads the CSR values as they are at that moment.
        self.cmd = stream.Endpoint(regs)
        csr_pending = Signal()
        csr_req  = Signal()
        csr_load = Signal()
        cmd_load = Signal()
        slot_free = Signal()
        self.comb += [
            slot_free.eq(~q_valid | q_consume),
            csr_req.eq(csr_pending | (self.op.fields.start & (self.op.fields.kind != KIND_IDLE))),
            csr_load.eq(csr_req & slot_free),
            self.cmd.ready.eq(slot_free & ~csr_req),
            cmd_load.eq(self.cmd.valid & self.cmd.ready & (self.cmd.kind != KIND_IDLE)),
            q_load.eq(csr_load | cmd_load),
        ]
        self.sync += csr_pending.eq(csr_req & ~slot_free)
        self.sync += [
            If(csr_load,
                q_valid.eq(1),
                *[q[n].eq(live[n]) for n, _ in regs],
            ).Elif(cmd_load,
                q_valid.eq(1),
                *[q[n].eq(getattr(self.cmd, n)) for n, _ in regs],
            ).Elif(q_consume,
                q_valid.eq(0),
            )
        ]

        width  = a["size"][0:16]
        height = a["size"][16:32]

        # ---- Op decode (active op) ------------------------------------------
        kind   = a["kind"]
        use_a  = Signal()
        use_b  = Signal()
        a_32   = Signal()
        fg_src = Signal()      # 1: fg = src pixel, 0: fg = color
        asel   = Signal(2)
        self.comb += Case(kind, {
            KIND_FILL:       [asel.eq(ASEL_FULL)],
            KIND_FILL_OPA:   [use_b.eq(1), asel.eq(ASEL_OPA)],
            KIND_FILL_MASK:  [use_a.eq(1), use_b.eq(1), asel.eq(ASEL_MASK)],
            KIND_COPY:       [use_a.eq(1), a_32.eq(1), fg_src.eq(1), asel.eq(ASEL_FULL)],
            KIND_BLEND_ARGB: [use_a.eq(1), use_b.eq(1), a_32.eq(1), fg_src.eq(1), asel.eq(ASEL_SRCA)],
            KIND_BLEND_OPA:  [use_a.eq(1), use_b.eq(1), a_32.eq(1), fg_src.eq(1), asel.eq(ASEL_OPA)],
            "default":       [asel.eq(ASEL_FULL)],
        })

        # ---- Memory units ---------------------------------------------------
        self.rda = rda = _Rect2DReader(rd_a)
        self.rdb = rdb = _Rect2DReader(rd_b)
        self.wru = wru = _Rect2DWriter(wr)
        go = Signal()
        self.comb += [
            rda.start.eq(go & use_a), rda.addr.eq(a["src_addr"]), rda.stride.eq(a["src_stride"]),
            rda.width.eq(width), rda.height.eq(height), rda.esize4.eq(a_32),
            rdb.start.eq(go & use_b), rdb.addr.eq(a["dst_addr"]), rdb.stride.eq(a["dst_stride"]),
            rdb.width.eq(width), rdb.height.eq(height), rdb.esize4.eq(1),
            wru.start.eq(go), wru.addr.eq(a["dst_addr"]), wru.stride.eq(a["dst_stride"]),
            wru.width.eq(width), wru.height.eq(height),
        ]

        # ---- Input join: exactly width*height pixels per op ------------------
        in_left_x = Signal(16)
        in_left_y = Signal(16)
        in_act    = Signal()
        ce        = Signal()          # pipeline advance
        in_valid  = Signal()
        in_fire   = Signal()
        self.comb += [
            in_valid.eq(in_act & (rda.source.valid | ~use_a) & (rdb.source.valid | ~use_b)),
            in_fire.eq(in_valid & ce),
            rda.source.ready.eq(in_fire & use_a),
            rdb.source.ready.eq(in_fire & use_b),
        ]
        self.sync += [
            If(go,
                in_act.eq((width != 0) & (height != 0)),
                in_left_x.eq(width),
                in_left_y.eq(height),
            ).Elif(in_fire,
                If(in_left_x == 1,
                    in_left_x.eq(width),
                    in_left_y.eq(in_left_y - 1),
                    If(in_left_y == 1, in_act.eq(0)),
                ).Else(
                    in_left_x.eq(in_left_x - 1),
                )
            )
        ]

        # ---- Blend pipeline (4 stages, all advance on ce) --------------------
        out_valid = Signal()
        self.comb += ce.eq(~out_valid | wru.sink.ready)

        opa = a["opa"]
        # S1: pick fg / bg / raw alpha.
        s1_v = Signal(); s1_fg = Signal(24); s1_bg = Signal(24); s1_ar = Signal(8); s1_ao = Signal(8)
        araw = Signal(8)
        aopa = Signal(8)
        self.comb += Case(asel, {
            ASEL_FULL: [araw.eq(255), aopa.eq(255)],
            ASEL_OPA:  [araw.eq(255), aopa.eq(opa)],
            ASEL_MASK: [araw.eq(rda.source.data[0:8]),   aopa.eq(opa)],
            ASEL_SRCA: [araw.eq(rda.source.data[24:32]), aopa.eq(opa)],
        })
        self.sync += If(ce,
            s1_v.eq(in_fire),
            s1_fg.eq(Mux(fg_src, rda.source.data[0:24], a["color"][0:24])),
            s1_bg.eq(rdb.source.data[0:24]),
            s1_ar.eq(araw),
            s1_ao.eq(aopa),
        )
        # S2: alpha = araw * opa / 255.
        s2_v = Signal(); s2_fg = Signal(24); s2_bg = Signal(24); s2_m = Signal(16)
        self.sync += If(ce,
            s2_v.eq(s1_v), s2_fg.eq(s1_fg), s2_bg.eq(s1_bg),
            s2_m.eq(s1_ar * s1_ao),
        )
        # S3: per-channel products.
        s3_v = Signal(); s3_pf = [Signal(16) for _ in range(3)]; s3_pb = [Signal(16) for _ in range(3)]
        alpha  = Signal(8)
        nalpha = Signal(8)
        self.comb += [alpha.eq(div255(s2_m)), nalpha.eq(255 - alpha)]
        self.sync += If(ce, s3_v.eq(s2_v))
        for c in range(3):
            self.sync += If(ce,
                s3_pf[c].eq(s2_fg[8*c:8*c+8] * alpha),
                s3_pb[c].eq(s2_bg[8*c:8*c+8] * nalpha),
            )
        # S4: sum and /255.
        out_px = Signal(32)
        self.sync += If(ce, out_valid.eq(s3_v))
        for c in range(3):
            ssum = Signal(16)
            self.comb += ssum.eq(s3_pf[c] + s3_pb[c])
            self.sync += If(ce, out_px[8*c:8*c+8].eq(div255(ssum)))
        self.sync += If(ce, out_px[24:32].eq(0xff))
        self.comb += [
            wru.sink.valid.eq(out_valid),
            wru.sink.data.eq(out_px),
        ]

        # ---- Control FSM ------------------------------------------------------
        op_done = Signal()
        self.comb += self.ev.done.trigger.eq(op_done)
        self.cmd_done = Signal()          # pulse: an op from the command stream completed
        self.comb += self.cmd_done.eq(op_done & a["tag"])
        settle = Signal(4)

        def promote():
            return [*[NextValue(a[n], q[n]) for n, _ in regs],
                    q_consume.eq(1), NextState("GO")]

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE", If(q_valid, *promote()))
        fsm.act("GO", go.eq(1), NextValue(settle, 0), NextState("RUN"))
        # Done when the writer has packed every pixel and the last word left its FIFO
        # (the DRAM controller has taken it); a few extra cycles let the pipeline
        # registers and the controller's write path settle.
        fsm.act("RUN",
            If(wru.idle & ~in_act & ~s1_v & ~s2_v & ~s3_v & ~out_valid,
                NextValue(settle, settle + 1),
                If(settle == 15,
                    op_done.eq(1),
                    If(q_valid, *promote()).Else(NextState("IDLE")),
                )
            ).Else(NextValue(settle, 0))
        )

        busy = self.busy = Signal()
        self.comb += [
            busy.eq(~fsm.ongoing("IDLE") | q_valid | csr_pending),
            self.status.fields.busy.eq(busy),
            self.status.fields.can_accept.eq(~q_valid & ~csr_pending),
        ]
        self.sync += [
            If(op_done, self.ops.status.eq(self.ops.status + 1)),
            If(busy, self.cycles.status.eq(self.cycles.status + 1)),
        ]

        # ---- Debug: the active op and where it waits (read while busy) -------------
        self.dbg_size  = CSRStatus(32, description="Active op: size.")
        self.dbg_dst   = CSRStatus(32, description="Active op: dst_addr.")
        self.dbg_src   = CSRStatus(32, description="Active op: src_addr.")
        self.dbg_color = CSRStatus(32, description="Active op: color.")
        self.dbg_left  = CSRStatus(32, description="Input join: rows left << 16 | pixels left in row.")
        self.dbg_px    = CSRStatus(32, description="Active op: pixels into the pipeline (15:0), "
                                   "pixels the writer accepted (31:16), mod 2^16.")
        px_in, px_out = Signal(16), Signal(16)
        self.sync += If(go, px_in.eq(0), px_out.eq(0)).Else(
            If(in_fire, px_in.eq(px_in + 1)),
            If(wru.sink.valid & wru.sink.ready, px_out.eq(px_out + 1)))
        self.dbg_state = CSRStatus(32, description=
            "0-2 kind, 3 tag, 4 RUN, 5 in_act, 6 s1_v, 7 s2_v, 8 s3_v, 9 out_valid, 10 wru.idle, "
            "11 wru.sink.ready, 12 use_a, 13 use_b, 14 rda.source.valid, 15 rdb.source.valid, "
            "16 rda.dma.sink.valid, 17 rda.dma.sink.ready, 18 rdb.dma.sink.valid, "
            "19 rdb.dma.sink.ready, 20 rda.dma.source.valid, 21 rdb.dma.source.valid, "
            "22 wr cmd.valid, 23 wr cmd.ready, 24 wr wdata.valid, 25 wr wdata.ready, 26-31 opa[7:2]")
        self.comb += [
            self.dbg_size.status.eq(a["size"]), self.dbg_dst.status.eq(a["dst_addr"]),
            self.dbg_src.status.eq(a["src_addr"]), self.dbg_color.status.eq(a["color"]),
            self.dbg_left.status.eq(Cat(in_left_x, in_left_y)),
            self.dbg_px.status.eq(Cat(px_in, px_out)),
            self.dbg_state.status.eq(Cat(
                a["kind"], a["tag"], fsm.ongoing("RUN"), in_act, s1_v, s2_v, s3_v, out_valid,
                wru.idle, wru.sink.ready, use_a, use_b, rda.source.valid, rdb.source.valid,
                rda.dma.sink.valid, rda.dma.sink.ready, rdb.dma.sink.valid, rdb.dma.sink.ready,
                rda.dma.source.valid, rdb.dma.source.valid,
                wr.cmd.valid, wr.cmd.ready, wr.wdata.valid, wr.wdata.ready, a["opa"][2:8])),
        ]
