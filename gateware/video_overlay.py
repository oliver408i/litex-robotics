"""VideoOverlay: a second hardware layer for LiteX's VideoFrameBuffer (LTDC-style).

A small ARGB8888 buffer in DRAM (straight alpha, as LVGL renders ARGB8888) is shown in a
window at (x0, y0) of size w x h and alpha-blended over the base framebuffer while the
pixels stream to the video PHY. Nothing is redrawn to move or update it: the HUD lives
here, so the main LVGL display never repaints under it.

    out = mix(ov.rgb, base.rgb, ov.a)   per channel, x/255 as (x + 1 + (x >> 8)) >> 8

Data path:
  sys:  frame-start pulse (from the pixel domain) -> address generator, one pass of
        (w/4)*h DRAM words from `base` (contiguous buffer, stride = w*4) per frame
        -> LiteDRAMDMAReader -> AsyncFIFO (128 bit) ->
  pix:  128->32 converter -> popped one pixel per active pixel inside the window.

`base` is latched at frame start (base_active reads it back), so overlay page flipping
works the same way as the main layer's (wrapper fix #17a). w must be a multiple of 4.

Robustness: if the FIFO runs dry inside the window, the base pixel is shown and a debt
is counted; the debt is paid back by discarding words outside the window, so the next
frame is aligned again. A frame that starts with enable=0 fetches nothing and flushes
the FIFO, so toggling enable off for one frame always resyncs. Config (pos/size) is
latched at frame start in both domains; change it with the overlay disabled.

The stream is video_data_layout (de/hsync/vsync/r/g/b); the pipeline adds 3 cycles of
latency to data and sync alike. Every clock is treated as a pixel beat (valid is only
asserted during de by VideoFrameBuffer; the PHY ignores it).
"""
from migen import *
from migen.genlib.cdc import MultiReg, PulseSynchronizer

from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import AutoCSR, CSRStorage, CSRStatus
from litex.soc.cores.video import video_data_layout

from litedram.frontend.dma import LiteDRAMDMAReader


def div255(x):
    return (x + 1 + (x >> 8)) >> 8


class VideoOverlay(LiteXModule, AutoCSR):
    def __init__(self, dram_port, clock_domain="sys", fifo_depth=512):
        self.sink   = sink   = stream.Endpoint(video_data_layout)   # pixel domain
        self.source = source = stream.Endpoint(video_data_layout)   # pixel domain

        self.enable      = CSRStorage(description="Show the overlay (takes effect at the next frame).")
        self.base        = CSRStorage(32, description="Overlay buffer byte address (ARGB8888, stride w*4), 16-byte aligned.")
        self.base_active = CSRStatus(32, description="Base in use this frame.")
        self.pos         = CSRStorage(32, description="(y0 << 16) | x0.")
        self.size        = CSRStorage(32, description="(h << 16) | w, w a multiple of 4.")
        self.underflow   = CSRStatus(32, description="Window pixels shown without overlay data, last frame.")

        dw = dram_port.data_width
        lw = log2_int(dw // 8)
        aw = dram_port.address_width
        cd = clock_domain
        pix = getattr(self.sync, cd)

        # ---- pixel domain: position, frame start --------------------------------
        # Every pixel clock is a beat: VideoFrameBuffer only asserts valid during de
        # (blanking beats have valid=0), and the PHY samples de/hsync/vsync on every
        # cycle regardless. So position/frame tracking must not wait for valid.
        fire = Signal()
        self.comb += fire.eq(sink.ready)
        vs_d, de_d = Signal(), Signal()
        frame_start = Signal()
        self.comb += frame_start.eq(fire & sink.vsync & ~vs_d)
        x = Signal(16)
        y = Signal(16)
        pix += If(fire,
            vs_d.eq(sink.vsync),
            de_d.eq(sink.de),
            If(frame_start,
                x.eq(0), y.eq(0),
            ).Elif(sink.de,
                x.eq(x + 1),
            ).Elif(de_d,                                # falling edge of de: next line
                x.eq(0), y.eq(y + 1),
            )
        )

        # ---- config into the pixel domain (quasi-static) -------------------------
        en_ms, pos_ms, size_ms = Signal(), Signal(32), Signal(32)
        self.specials += [
            MultiReg(self.enable.storage, en_ms, cd),
            MultiReg(self.pos.storage, pos_ms, cd),
            MultiReg(self.size.storage, size_ms, cd),
        ]
        en_f, flush_f = Signal(), Signal()
        x0, x1, y0, y1 = Signal(16), Signal(17), Signal(16), Signal(17)
        uf_cnt, uf_last = Signal(32), Signal(32)
        pix += If(frame_start,
            en_f.eq(en_ms),
            flush_f.eq(~en_ms),
            x0.eq(pos_ms[0:16]),  x1.eq(pos_ms[0:16] + size_ms[0:16]),
            y0.eq(pos_ms[16:32]), y1.eq(pos_ms[16:32] + size_ms[16:32]),
            uf_last.eq(uf_cnt),
        )
        self.specials += MultiReg(uf_last, self.underflow.status)

        # ---- frame-start pulse to sys, address generator --------------------------
        self.ps = ps = PulseSynchronizer(cd, "sys")
        self.comb += ps.i.eq(frame_start)

        self.dma = dma = LiteDRAMDMAReader(dram_port, fifo_depth=16, fifo_buffered=False)
        pend, act = Signal(), Signal()
        addr = Signal(aw)
        col, wpr = Signal(14), Signal(14)
        row = Signal(16)
        w_s = self.size.storage[0:16]
        h_s = self.size.storage[16:32]
        self.comb += [
            dma.sink.valid.eq(act),
            dma.sink.address.eq(addr),
        ]
        self.sync += [
            If(ps.o, pend.eq(1)),
            If(pend & ~act,
                pend.eq(0),
                self.base_active.status.eq(self.base.storage),
                addr.eq(self.base.storage[lw:lw+aw]),
                wpr.eq(w_s[2:16]), col.eq(w_s[2:16]),
                row.eq(h_s),
                act.eq(self.enable.storage & (w_s[2:16] != 0) & (h_s != 0)),
            ).Elif(act & dma.sink.ready,
                addr.eq(addr + 1),
                If(col == 1,
                    col.eq(wpr),
                    row.eq(row - 1),
                    If(row == 1, act.eq(0)),
                ).Else(
                    col.eq(col - 1),
                )
            )
        ]

        # ---- CDC FIFO + width converter -------------------------------------------
        self.cdc = cdc = ClockDomainsRenamer({"write": "sys", "read": cd})(
            stream.AsyncFIFO([("data", dw)], fifo_depth, buffered=True))
        self.conv = conv = ClockDomainsRenamer(cd)(stream.Converter(dw, 32))
        self.comb += [
            dma.source.connect(cdc.sink),
            cdc.source.connect(conv.sink),
        ]
        ovp = conv.source

        # ---- pop / debt (pixel domain) ---------------------------------------------
        in_win = Signal()
        self.comb += in_win.eq(en_f & sink.de & (x >= x0) & (x < x1) & (y >= y0) & (y < y1))
        debt = Signal(32)
        pop, use = Signal(), Signal()
        self.comb += [
            use.eq(fire & in_win & ovp.valid),
            pop.eq(use | (fire & ~in_win & ovp.valid & ((debt != 0) | flush_f))),
            ovp.ready.eq(pop),
        ]
        pix += [
            If(fire & in_win & ~ovp.valid,
                debt.eq(debt + 1),
                uf_cnt.eq(uf_cnt + 1),
            ).Elif(fire & ~in_win & ovp.valid & (debt != 0),
                debt.eq(debt - 1),
            ),
            If(frame_start, uf_cnt.eq(0)),
        ]

        # ---- blend pipeline (pixel domain, 3 stages) -------------------------------
        ce = Signal()
        self.comb += [
            ce.eq(~source.valid | source.ready),
            sink.ready.eq(ce),
        ]
        ctl = ["de", "hsync", "vsync"]
        s1 = {n: Signal(name="s1_" + n) for n in ctl}
        s2 = {n: Signal(name="s2_" + n) for n in ctl}
        s1_v, s2_v = Signal(), Signal()
        s1_b, s1_o = Signal(24), Signal(24)
        s1_a = Signal(8)
        pix += If(ce,
            s1_v.eq(sink.valid),
            *[s1[n].eq(getattr(sink, n)) for n in ctl],
            s1_b.eq(Cat(sink.b, sink.g, sink.r)),
            s1_o.eq(ovp.data[0:24]),
            s1_a.eq(Mux(use, ovp.data[24:32], 0)),
        )
        na = Signal(8)
        self.comb += na.eq(255 - s1_a)
        pf = [Signal(16) for _ in range(3)]
        pb = [Signal(16) for _ in range(3)]
        pix += If(ce,
            s2_v.eq(s1_v),
            *[s2[n].eq(s1[n]) for n in ctl],
            *[pf[c].eq(s1_o[8*c:8*c+8] * s1_a) for c in range(3)],
            *[pb[c].eq(s1_b[8*c:8*c+8] * na) for c in range(3)],
        )
        outc = [Signal(8) for _ in range(3)]       # b, g, r
        sums = [Signal(16) for _ in range(3)]
        self.comb += [sums[c].eq(pf[c] + pb[c]) for c in range(3)]
        pix += If(ce,
            source.valid.eq(s2_v),
            *[getattr(source, n).eq(s2[n]) for n in ctl],
            *[outc[c].eq(div255(sums[c])) for c in range(3)],
        )
        self.comb += [source.b.eq(outc[0]), source.g.eq(outc[1]), source.r.eq(outc[2])]
