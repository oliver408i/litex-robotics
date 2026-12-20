"""NetDisplayRx: network-attached display input -- UDP packets -> framebuffer in DRAM.

The host (the SBC) renders and sends pixels; this block writes them into the back
buffer and flips. Transport: a UDP port (LiteEth crossbar, 32-bit, sys domain) and/or raw
EtherType 0x88B5 frames (gateware/rawether.py: RawEthPort + NetDispFrontMux) -- the same
packets either way, replies go back on the path a request came in on.

Packet format (little-endian, 16-byte header, then payload):
    u16 magic 0x4644 ("DF")  u8 version (1)  u8 op
    u16 frame                u16 seq (packet index within the frame)
    u16 x   u16 y   u16 n    u8 buf (0..2)  u8 flags
  op 1  WRITE_565   payload = n RGB565 pixels (2 B each), written at (x, y) .. (x+n-1, y)
  op 2  WRITE_8888  payload = n XRGB8888 pixels (4 B each), same placement. buf 3 = the
                    resource heap (CSR heap, same stride): bytes are written raw (alpha kept),
                    for ARGB images and A8 glyph masks the DAU reads.
  op 3  FLIP        show buffer `buf` from the next frame on; n = packets the host sent
                    for this frame (pixel + DAU packets). Replied (op 0x83) once the scanout uses it. Non-blocking:
                    packets after a FLIP keep being processed while it waits for the frame
                    boundary (only a second FLIP stalls until the first is done). With three
                    buffers the host draws frame f+1 while flip f is pending (triple buffering).
  op 4  STATUS      replied (op 0x84) immediately.
  op 5  REGSEQ      n steps of 16 bytes each, run in order on the SoC bus through this
                    block's own wishbone master (control plane: DDC/CI over the hardware
                    I2C core, overlay, video enable, any register):
                      u32 kind  1 WRITE  addr <- value
                                2 READ   append [addr] to the reply (up to 32 reads)
                                3 WAIT   poll until ([addr] & mask) == value (timeout ~21 ms
                                         -> error, remaining steps skipped)
                                4 DELAY  value sys-clock cycles
                      u32 addr (byte address)   u32 value   u32 mask
                    Replied (op 0x85): u16 frame, u16 status (steps done, bit 15 = error),
                    u32 nreads, u32 reserved, then nreads x u32 read values.
  op 6  DAU         n DAU op records of 20 bytes each, queued to the DAU's command port
                    (hardware FIFO, 512 records; the parser only waits when it is full):
                      u32 w0  kind (8: 1 FILL 2 FILL_OPA 3 FILL_MASK 4 COPY 5 BLEND_ARGB
                              6 BLEND_OPA) | dst_buf << 8 | src_buf << 10 | opa << 16
                      u32 w1  dst_x | dst_y << 16          (pixels)
                      u32 w2  w | h << 16                  (w == 0 or h == 0: skipped)
                      u32 w3  src_x | src_y << 16          (src_x in bytes for FILL_MASK)
                      u32 w4  color 0xXXRRGGBB
                    Buffers as `buf` (0..2 framebuffers, 3 heap), all with the CSR stride:
                    address = base[buf] + y * stride + 4 * x (+ x for a FILL_MASK source).
                    No reply; counts towards the frame like a pixel packet (FLIP `got`).
                    DAU ops run in order among themselves but are NOT ordered
                    against pixel packets (the host keeps them on disjoint pixels). A FLIP
                    takes effect only after every DAU op received before it has completed.
A pixel packet is one contiguous run on one row (x + n <= width); the host splits rects.

Reply (16 bytes): u16 magic, u8 version, u8 op|0x80, u16 frame, u16 got (packets of
`frame` received before the FLIP; STATUS: so far), u32 drops (total packets dropped), u32 rx_packets (total).

Robustness rules (Etherbone wedges when its buffer overflows mid-packet; this must not):
  * the UDP sink is ALWAYS ready -- nothing ever backs up into LiteEth;
  * packets go into a buffer with a provisional write pointer and are committed only when
    complete and error-free; if a full-size packet might not fit at its start, the whole
    packet is dropped (counted), never truncated.
"""
from migen import *
from migen.genlib.fsm import FSM, NextState, NextValue

from litex.gen import LiteXModule
from litex.soc.interconnect import stream, wishbone
from litex.soc.interconnect.csr import AutoCSR, CSRStorage, CSRStatus

from gateware.dau import _Rect2DWriter, CMD_LAYOUT, KIND_FILL_MASK

MAGIC   = 0x4644
VERSION = 1
OP_WRITE_565, OP_WRITE_8888, OP_FLIP, OP_STATUS, OP_REGSEQ, OP_DAU = 1, 2, 3, 4, 5, 6
DAU_FIFO_DEPTH = 512        # records; > the most one frame needs (105 measured), so the
                            # parser practically never waits on it
RS_WRITE, RS_READ, RS_WAIT, RS_DELAY = 1, 2, 3, 4
RS_MAX_READS   = 32
RS_WAIT_CYCLES = 1 << 21           # ~21 ms at 100 MHz
MAX_PAYLOAD = 1500          # largest payload accepted: raw-EtherType frame at 1500 MTU
                            # (UDP carries at most 1472); the room check reserves this much


def rgb565_to_xrgb(p):
    """Expand 16-bit RGB565 to 0xFFRRGGBB with bit replication."""
    r, g, b = p[11:16], p[5:11], p[0:5]
    return Cat(Cat(b[2:5], b), Cat(g[4:6], g), Cat(r[2:5], r), C(0xff, 8))


class NetDisplayRx(LiteXModule, AutoCSR):
    """udp: LiteEthUDPUserPort (dw=32, sys domain). dram_port: LiteDRAM native write port.
    flip_active: input, the base address the scanout currently uses (to detect flip done).
    Outputs flip_req (pulse) + flip_base for the scanout's base register.
    dau_cmd: DAU op records (connect to DAU.cmd); dau_cmd_done: input, DAU.cmd_done."""
    def __init__(self, udp, dram_port, flip_active, fb0=0x40c00000, fb1=0x40f00000,
                 fb2=0x41800000, heap=0x42000000, stride=4096, depth=1024, udp_src_port=5000,
                 wait_cycles=RS_WAIT_CYCLES, dau_fifo_depth=DAU_FIFO_DEPTH,
                 max_payload=MAX_PAYLOAD):
        self.flip_req  = Signal()
        self.flip_base = Signal(32)
        self.dau_cmd      = stream.Endpoint(CMD_LAYOUT)
        self.dau_cmd_done = Signal()
        # REGSEQ bus master (connect with soc.bus.add_master)
        self.wb = wb = wishbone.Interface(data_width=32, adr_width=30, addressing="word")

        self.fb0      = CSRStorage(32, reset=fb0, description="Buffer 0 base address.")
        self.fb1      = CSRStorage(32, reset=fb1, description="Buffer 1 base address.")
        self.fb2      = CSRStorage(32, reset=fb2, description="Buffer 2 base address.")
        self.heap     = CSRStorage(32, reset=heap, description="Resource heap base (buf 3): raw writes, "
                                   "no alpha forcing -- ARGB images and A8 masks for the DAU.")
        self.stride   = CSRStorage(32, reset=stride, description="Bytes per framebuffer row.")
        self.rx_packets = CSRStatus(32, description="Packets accepted (committed).")
        self.rx_dropped = CSRStatus(32, description="Packets dropped (no room / error).")
        self.rx_bad     = CSRStatus(32, description="Committed packets with a bad header.")
        self.dau_cmds   = CSRStatus(32, description="DAU op records queued (op 6).")
        self.dau_done   = CSRStatus(32, description="Queued DAU ops completed.")
        self.dau_level  = CSRStatus(16, description="DAU command FIFO level (debug).")

        aw = log2_int(depth)
        mem = Memory(32, depth)
        wp = mem.get_port(write_capable=True)
        rp = mem.get_port(async_read=False)
        self.specials += mem, wp, rp

        # ---- front end: always-ready packet buffer with provisional commit -------
        src = udp.source
        self.comb += src.ready.eq(1)
        wr_spec, wr_commit, rd = Signal(aw + 1), Signal(aw + 1), Signal(aw + 1)
        used = Signal(aw + 1)
        self.comb += used.eq(wr_spec - rd)
        room = Signal()
        self.comb += room.eq((depth - used) >= (max_payload // 4 + 2))

        desc = stream.SyncFIFO([("words", aw + 1), ("bytes", 16), ("ip", 32), ("port", 16)], 16)
        self.desc = desc
        in_pkt, dropping = Signal(), Signal()
        nwords = Signal(aw + 1)
        err = Signal()
        self.comb += [
            wp.adr.eq(wr_spec[:aw]),
            wp.dat_w.eq(src.data),
        ]
        first = Signal()
        self.comb += first.eq(src.valid & ~in_pkt)
        store = Signal()
        self.comb += store.eq(src.valid & ((first & room & desc.sink.ready) | (in_pkt & ~dropping)))
        self.comb += wp.we.eq(store)
        commit = Signal()
        self.comb += commit.eq(store & src.last & ~(err | (src.error != 0)))
        self.comb += [
            desc.sink.valid.eq(commit),
            desc.sink.words.eq(Mux(first, 1, nwords + 1)),
            desc.sink.bytes.eq(src.length),
            desc.sink.ip.eq(src.ip_address),
            desc.sink.port.eq(src.src_port),
        ]
        self.sync += [
            If(src.valid,
                If(first,
                    in_pkt.eq(~src.last),
                    If(room & desc.sink.ready,
                        dropping.eq(0), nwords.eq(1), err.eq(src.error != 0),
                        wr_spec.eq(wr_spec + 1),
                    ).Else(
                        dropping.eq(1),
                    ),
                ).Else(
                    If(src.last, in_pkt.eq(0)),
                    If(~dropping,
                        wr_spec.eq(wr_spec + 1),
                        nwords.eq(nwords + 1),
                        If(src.error != 0, err.eq(1)),
                    ),
                ),
                # end of packet: commit or roll back
                If(src.last,
                    If(commit,
                        wr_commit.eq(wr_spec + 1),
                        self.rx_packets.status.eq(self.rx_packets.status + 1),
                    ).Elif(first & ~(room & desc.sink.ready) | dropping & ~first,
                        self.rx_dropped.status.eq(self.rx_dropped.status + 1),
                    ).Else(                                   # error: roll back
                        wr_spec.eq(wr_commit),
                        self.rx_dropped.status.eq(self.rx_dropped.status + 1),
                    ),
                ),
            )
        ]

        # ---- back end: header parse, pixel DMA, flip, replies ----------------------
        self.wru = wru = _Rect2DWriter(dram_port)
        hdr = [Signal(32) for _ in range(4)]
        op, frame, seq = Signal(8), Signal(16), Signal(16)
        hx, hy, hn, hbuf = Signal(16), Signal(16), Signal(16), Signal(2)
        self.comb += [
            op.eq(hdr[0][24:32]), frame.eq(hdr[1][0:16]), seq.eq(hdr[1][16:32]),
            hx.eq(hdr[2][0:16]), hy.eq(hdr[2][16:32]), hn.eq(hdr[3][0:16]), hbuf.eq(hdr[3][16:18]),
        ]
        hdr_ok = Signal()
        self.comb += hdr_ok.eq((hdr[0][0:16] == MAGIC) & (hdr[0][16:24] == VERSION))
        pkt_words = Signal(aw + 1)
        hi = Signal(3)
        cur_frame, got = Signal(16), Signal(16)
        reply_op, reply_frame, reply_got = Signal(8), Signal(16), Signal(16)
        rip, rport = Signal(32), Signal(16)       # reply destination (reply engine)
        pip, pport = Signal(32), Signal(16)       # sender of the packet being parsed
        flip_pending, flip_target = Signal(), Signal(32)
        # pending replies (filled by the parser, sent by the reply engine)
        flip_done_req, f_frame, f_got, f_ip, f_port = Signal(), Signal(16), Signal(16), Signal(32), Signal(16)
        status_req, s_frame, s_got, s_ip, s_port = Signal(), Signal(16), Signal(16), Signal(32), Signal(16)
        regseq_req, q_frame, q_ip, q_port = Signal(), Signal(16), Signal(32), Signal(16)
        rs_steps, rs_done, rs_nreads = Signal(16), Signal(15), Signal(6)
        rs_err, rs_i = Signal(), Signal(3)
        st = [Signal(32, name=f"rs_st{i}") for i in range(4)]     # kind, addr, value, mask
        rs_tmo = Signal(32)

        # payload read: rd pointer walks the packet; rp has 1-cycle latency
        rd_adr = Signal(aw + 1)
        adv = Signal()                   # pixel path moves to the next word this cycle
        rd_next = Signal(aw + 1)
        self.comb += [rd_next.eq(rd_adr + 1), rp.adr.eq(Mux(adv, rd_next, rd_adr)[:aw])]
        pay_left = Signal(16)            # pixels left
        is565, half = Signal(), Signal()
        raw = Signal()                           # buf 3: resource heap, keep bytes as sent
        word_valid = Signal()
        word = Signal(32)
        self.comb += word.eq(rp.dat_r)

        # pixel stream into the writer
        px_valid = Signal()
        px = Signal(32)
        self.comb += [
            px.eq(Mux(is565, rgb565_to_xrgb(Mux(half, word[16:32], word[0:16])),
                      Mux(raw, word, word | 0xff000000))),
            wru.sink.valid.eq(px_valid),
            wru.sink.data.eq(px),
        ]
        go = Signal()
        base_sel = Signal(32)
        self.comb += base_sel.eq(Array([self.fb0.storage, self.fb1.storage,
                                        self.fb2.storage, self.heap.storage])[hbuf])
        row_addr = Signal(32)
        self.comb += [
            wru.start.eq(go),
            wru.addr.eq(row_addr),
            wru.stride.eq(self.stride.storage),
            wru.width.eq(hn),
            wru.height.eq(1),
        ]

        tx = udp.sink
        txi = Signal(6)
        reply_w2, reply_w3 = Signal(32), Signal(32)
        reply_len = Signal(6)                     # in 32-bit words, >= 4
        rbuf = Array(Signal(32, name=f"rs_rbuf{i}") for i in range(RS_MAX_READS))
        reply_hdr = Array([
            Cat(C(MAGIC, 16), C(VERSION, 8), reply_op),
            Cat(reply_frame, reply_got),
            reply_w2,
            reply_w3,
        ])
        tx_last = Signal()
        self.comb += [
            tx_last.eq(txi == reply_len - 1),
            tx.ip_address.eq(rip),
            tx.dst_port.eq(rport),
            tx.src_port.eq(udp_src_port),
            tx.length.eq(reply_len << 2),
            tx.data.eq(Mux(txi < 4, reply_hdr[txi[:2]], rbuf[(txi - 4)[:5]])),
            tx.last.eq(tx_last),
            tx.last_be.eq(Mux(tx_last, 0b1000, 0)),
        ]

        mul = Signal(32)
        self.comb += mul.eq(hy * self.stride.storage)

        # DAU op records
        dau_left = Signal(16)
        dau_i = Signal(3)
        dw = [Signal(32, name=f"dau_w{k}") for k in range(5)]
        d_off, s_off = Signal(32), Signal(32)
        self.dfifo = dfifo = stream.SyncFIFO(CMD_LAYOUT, dau_fifo_depth, buffered=True)
        self.comb += [dfifo.source.connect(self.dau_cmd), self.dau_level.status.eq(dfifo.level)]
        bases = Array([self.fb0.storage, self.fb1.storage, self.fb2.storage, self.heap.storage])
        d_kind = dw[0][0:8]
        self.comb += [
            dfifo.sink.kind.eq(d_kind),
            dfifo.sink.dst_addr.eq(bases[dw[0][8:10]] + d_off + (dw[1][0:16] << 2)),
            dfifo.sink.dst_stride.eq(self.stride.storage),
            dfifo.sink.src_addr.eq(bases[dw[0][10:12]] + s_off +
                                   Mux(d_kind == KIND_FILL_MASK, dw[3][0:16], dw[3][0:16] << 2)),
            dfifo.sink.src_stride.eq(self.stride.storage),
            dfifo.sink.size.eq(dw[2]),
            dfifo.sink.color.eq(dw[4]),
            dfifo.sink.opa.eq(dw[0][16:24]),
            dfifo.sink.tag.eq(1),
        ]
        self.sync += If(self.dau_cmd_done, self.dau_done.status.eq(self.dau_done.status + 1))
        # FLIP gating: the DAU ops queued before the FLIP must have completed
        flip_need = Signal(32)
        dau_caught_up = Signal()
        self.comb += dau_caught_up.eq(~(self.dau_done.status - flip_need)[31])

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(desc.source.valid,
                NextValue(pkt_words, desc.source.words),
                NextValue(pip, desc.source.ip),
                NextValue(pport, desc.source.port),
                NextValue(rd_adr, rd),
                NextValue(hi, 0),
                NextState("HDR_ADDR"),
            )
        )
        # read 4 header words (adr presented this cycle, data next)
        fsm.act("HDR_ADDR",
            NextValue(rd_adr, rd_adr + 1),
            NextState("HDR"),
        )
        fsm.act("HDR",
            NextValue(hdr[0], hdr[1]), NextValue(hdr[1], hdr[2]),
            NextValue(hdr[2], hdr[3]), NextValue(hdr[3], word),
            NextValue(hi, hi + 1),
            If(hi == 3,
                NextState("DECODE"),
            ).Else(
                NextValue(rd_adr, rd_adr + 1),
            )
        )
        fsm.act("DECODE",
            If(~hdr_ok | (pkt_words < 4),
                NextValue(self.rx_bad.status, self.rx_bad.status + 1),
                NextState("DONE"),
            ).Else(
                # only pixel and DAU packets count towards a frame (STATUS/FLIP/REGSEQ do not)
                If((op == OP_WRITE_565) | (op == OP_WRITE_8888) | (op == OP_DAU),
                    If(frame != cur_frame,
                        NextValue(cur_frame, frame), NextValue(got, 1),
                    ).Else(
                        NextValue(got, got + 1),
                    ),
                ),
                If((op == OP_WRITE_565) | (op == OP_WRITE_8888),
                    NextValue(is565, op == OP_WRITE_565),
                    NextValue(raw, hbuf == 3),
                    NextValue(half, 0),
                    NextValue(pay_left, hn),
                    NextValue(row_addr, base_sel + mul + (hx << 2)),
                    NextState("PIX_START"),
                ).Elif(op == OP_FLIP,
                    NextState("FLIP"),
                ).Elif(op == OP_REGSEQ,
                    If(pkt_words < 4 + (hn << 2),            # steps beyond the packet
                        NextValue(self.rx_bad.status, self.rx_bad.status + 1),
                        NextState("DONE"),
                    ).Else(
                        NextValue(rs_steps, hn),
                        NextState("RS_START"),
                    ),
                ).Elif(op == OP_DAU,
                    If(pkt_words < 4 + (hn << 2) + hn,       # records beyond the packet
                        NextValue(self.rx_bad.status, self.rx_bad.status + 1),
                        NextState("DONE"),
                    ).Else(
                        NextValue(dau_left, hn),
                        NextState("DAU_NEXT"),
                    ),
                ).Elif(op == OP_STATUS,
                    If(~status_req,                  # one STATUS reply pending at most
                        NextValue(status_req, 1),
                        NextValue(s_frame, cur_frame), NextValue(s_got, got),
                        NextValue(s_ip, pip), NextValue(s_port, pport),
                    ),
                    NextState("DONE"),
                ).Else(
                    NextValue(self.rx_bad.status, self.rx_bad.status + 1),
                    NextState("DONE"),
                ),
            )
        )
        # pixel DMA: rd_adr points at the first payload word (word 4)
        fsm.act("PIX_START",
            go.eq(hn != 0),
            If(hn == 0, NextState("DONE")).Else(NextState("PIX_ADDR")),
        )
        fsm.act("PIX_ADDR",                     # first payload word: address now, data next
            NextState("PIX"),
        )
        # One pixel per cycle: when a word is used up, the next word's address goes to
        # the (synchronous) read port in the same cycle (adv), so there is no bubble.
        fsm.act("PIX",
            px_valid.eq(1),
            If(wru.sink.ready,
                NextValue(pay_left, pay_left - 1),
                If(is565 & ~half,
                    NextValue(half, 1),           # same word, upper half next
                ).Else(
                    adv.eq(1),
                    NextValue(half, 0),
                    NextValue(rd_adr, rd_next),
                ),
                If(pay_left == 1, NextState("PIX_DRAIN")),
            )
        )
        fsm.act("PIX_DRAIN",
            If(wru.idle, NextState("DONE")),
        )
        # FLIP: register it and move on (only stalls while an earlier flip or its reply
        # is still outstanding). The flip completes at the scanout's frame boundary.
        fsm.act("FLIP",
            If(~flip_pending & ~flip_done_req,
                NextValue(flip_target, base_sel),
                NextValue(flip_pending, 1),
                NextValue(flip_need, self.dau_cmds.status),
                NextValue(f_frame, frame),
                NextValue(f_got, Mux(frame != cur_frame, 0, got)),   # pixel packets of `frame`
                NextValue(f_ip, pip), NextValue(f_port, pport),
                NextState("DONE"),
            )
        )
        # ---- REGSEQ: control-plane register steps on the SoC bus ----------------------
        # rd_adr points at the first payload word. rbuf is shared with the reply engine,
        # so wait until the previous REGSEQ reply has gone out.
        fsm.act("RS_START",
            If(~regseq_req,
                NextValue(rs_done, 0), NextValue(rs_nreads, 0), NextValue(rs_err, 0),
                NextState("RS_NEXT"),
            )
        )
        fsm.act("RS_NEXT",
            If((rs_steps == 0) | rs_err,
                NextState("RS_REPLY"),
            ).Else(
                NextValue(rs_i, 0),
                NextState("RS_ADDR"),
            )
        )
        fsm.act("RS_ADDR",                         # present the step's first word
            NextValue(rd_adr, rd_adr + 1),
            NextState("RS_RD"),
        )
        fsm.act("RS_RD",                           # shift in kind, addr, value, mask
            NextValue(st[0], st[1]), NextValue(st[1], st[2]),
            NextValue(st[2], st[3]), NextValue(st[3], word),
            NextValue(rs_i, rs_i + 1),
            If(rs_i == 3,
                NextValue(rs_tmo, 0),
                NextState("RS_EXEC"),
            ).Else(
                NextValue(rd_adr, rd_adr + 1),
            )
        )
        step_done = [NextValue(rs_steps, rs_steps - 1), NextValue(rs_done, rs_done + 1),
                     NextState("RS_NEXT")]
        fsm.act("RS_EXEC",
            Case(st[0][0:8], {
                RS_WRITE: NextState("RS_BUS_W"),
                RS_READ:  NextState("RS_BUS_R"),
                RS_WAIT:  NextState("RS_BUS_R"),
                RS_DELAY: NextState("RS_DELAY"),
                "default": [NextValue(rs_err, 1), NextState("RS_NEXT")],
            })
        )
        self.comb += [wb.adr.eq(st[1][2:32]), wb.sel.eq(0b1111), wb.dat_w.eq(st[2])]
        fsm.act("RS_BUS_W",
            wb.cyc.eq(1), wb.stb.eq(1), wb.we.eq(1),
            If(wb.ack, *step_done),
        )
        fsm.act("RS_BUS_R",
            wb.cyc.eq(1), wb.stb.eq(1),
            If(wb.ack,
                If(st[0][0:8] == RS_READ,
                    If(rs_nreads < RS_MAX_READS,
                        NextValue(rbuf[rs_nreads[:5]], wb.dat_r),
                        NextValue(rs_nreads, rs_nreads + 1),
                    ),
                    *step_done,
                ).Elif((wb.dat_r & st[3]) == st[2],          # WAIT satisfied
                    *step_done,
                ).Elif(rs_tmo >= wait_cycles,
                    NextValue(rs_err, 1), NextState("RS_NEXT"),
                ).Else(
                    NextState("RS_GAP"),                     # poll again
                )
            )
        )
        fsm.act("RS_GAP",                          # drop cyc for a cycle between polls
            NextValue(rs_tmo, rs_tmo + 8),
            NextState("RS_BUS_R"),
        )
        fsm.act("RS_DELAY",
            NextValue(rs_tmo, rs_tmo + 1),
            If(rs_tmo >= st[2], *step_done),
        )
        fsm.act("RS_REPLY",
            NextValue(regseq_req, 1),
            NextValue(q_frame, frame), NextValue(q_ip, pip), NextValue(q_port, pport),
            NextState("DONE"),
        )

        # ---- DAU: compact op records -> command FIFO -> DAU command port ----------------
        fsm.act("DAU_NEXT",
            If(dau_left == 0,
                NextState("DONE"),
            ).Else(
                NextValue(dau_i, 0),
                NextState("DAU_ADDR"),
            )
        )
        fsm.act("DAU_ADDR",
            NextValue(rd_adr, rd_adr + 1),
            NextState("DAU_RD"),
        )
        fsm.act("DAU_RD",                          # shift in w0..w4
            *[NextValue(dw[k], dw[k + 1]) for k in range(4)],
            NextValue(dw[4], word),
            NextValue(dau_i, dau_i + 1),
            If(dau_i == 4,
                NextState("DAU_MUL"),
            ).Else(
                NextValue(rd_adr, rd_adr + 1),
            )
        )
        fsm.act("DAU_MUL",                         # row offsets (registered: DSP timing)
            NextValue(d_off, dw[1][16:32] * self.stride.storage),
            NextValue(s_off, dw[3][16:32] * self.stride.storage),
            NextState("DAU_PUSH"),
        )
        fsm.act("DAU_PUSH",
            If((dw[2][0:16] == 0) | (dw[2][16:32] == 0),     # empty rect: nothing to do
                NextValue(dau_left, dau_left - 1),
                NextState("DAU_NEXT"),
            ).Else(
                dfifo.sink.valid.eq(1),
                If(dfifo.sink.ready,
                    NextValue(dau_left, dau_left - 1),
                    NextValue(self.dau_cmds.status, self.dau_cmds.status + 1),
                    NextState("DAU_NEXT"),
                )
            )
        )

        fsm.act("DONE",
            desc.source.ready.eq(1),
            NextValue(rd, rd + pkt_words),
            NextState("IDLE"),
        )
        self.comb += [self.flip_base.eq(flip_target), self.flip_req.eq(flip_pending & dau_caught_up)]
        # flip completion (set/clear never coincide: FLIP only sets when both are 0)
        self.sync += If(flip_pending & dau_caught_up & (flip_active == flip_target),
                        flip_pending.eq(0), flip_done_req.eq(1))

        # reply engine: flip-done first, then STATUS
        self.rfsm = rfsm = FSM(reset_state="IDLE")
        rfsm.act("IDLE",
            If(flip_done_req,
                NextValue(reply_op, 0x80 | OP_FLIP), NextValue(reply_frame, f_frame),
                NextValue(reply_got, f_got), NextValue(rip, f_ip), NextValue(rport, f_port),
                NextValue(reply_w2, self.rx_dropped.status), NextValue(reply_w3, self.rx_packets.status),
                NextValue(reply_len, 4),
                NextValue(flip_done_req, 0),
                NextState("SEND"),
            ).Elif(status_req,
                NextValue(reply_op, 0x80 | OP_STATUS), NextValue(reply_frame, s_frame),
                NextValue(reply_got, s_got), NextValue(rip, s_ip), NextValue(rport, s_port),
                NextValue(reply_w2, self.rx_dropped.status), NextValue(reply_w3, self.rx_packets.status),
                NextValue(reply_len, 4),
                NextValue(status_req, 0),
                NextState("SEND"),
            ).Elif(regseq_req,
                NextValue(reply_op, 0x80 | OP_REGSEQ), NextValue(reply_frame, q_frame),
                NextValue(reply_got, Cat(rs_done, rs_err)), NextValue(rip, q_ip), NextValue(rport, q_port),
                NextValue(reply_w2, rs_nreads), NextValue(reply_w3, 0),
                NextValue(reply_len, 4 + rs_nreads),
                NextState("SEND_RS"),
            )
        )
        rfsm.act("SEND",
            tx.valid.eq(1),
            If(tx.ready,
                NextValue(txi, txi + 1),
                If(tx_last, NextValue(txi, 0), NextState("IDLE")),
            )
        )
        rfsm.act("SEND_RS",                         # REGSEQ reply: free rbuf when done
            tx.valid.eq(1),
            If(tx.ready,
                NextValue(txi, txi + 1),
                If(tx_last, NextValue(txi, 0), NextValue(regseq_req, 0), NextState("IDLE")),
            )
        )
        self.idle = Signal()             # nothing queued or in progress
        self.comb += self.idle.eq(fsm.ongoing("IDLE") & ~desc.source.valid & ~in_pkt)
