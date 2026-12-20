"""Raw-EtherType transport for NetDisplayRx (and anything else that speaks LiteEth's UDP
user-port interface): no IPv4, no UDP, the 16-byte NetDisplayRx header follows the
Ethernet header directly.

RawEthPort   adapts a LiteEth MAC crossbar port (one EtherType, 8-bit, the Ethernet core's
             clock domain) to a 32-bit LiteEthUDPUserPort-shaped interface in clock domain
             `cd`. Add it as a submodule OF THE ETHERNET CORE (like the UDP crossbar's own
             ports): LiteX renames the core's "sys" to the PHY's eth_rx domain, so the MAC
             side here must be "sys" as seen inside the core.
             RX: the frame's payload, first byte in bits 7:0 (as the UDP path delivers it);
             ip_address = 0 and src_port = 0 mark "came in raw". Ethernet pads short
             frames to 46 payload bytes -- the receiver ignores bytes past its header's n.
             TX: frames go to the MAC address of the last raw sender (one host on the link).
NetDispFrontMux  merges a UDP port and a raw port into one interface for NetDisplayRx.
             Both inputs are ALWAYS ready (nothing backs up into LiteEth): a packet that
             starts while the other input's packet is being forwarded is dropped whole
             (counted). Replies with ip_address == 0 go out raw, all others over UDP.

EtherType 0x88B5 = IEEE 802 Local Experimental EtherType 1.
"""
from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import AutoCSR, CSRStatus

from liteeth.common import eth_udp_user_description
from liteeth.core.udp import LiteEthUDPUserPort

ETHERTYPE_NETDISP = 0x88B5


class RawEthPort(LiteXModule):
    def __init__(self, mac_port, mac_address, ethertype=ETHERTYPE_NETDISP, cd="sys"):
        assert len(mac_port.source.data) == 8, "8-bit Ethernet core datapath expected"
        self.port = port = LiteEthUDPUserPort(32)       # user side (domain `cd`)
        self.peer_mac = peer = Signal(48)               # last raw sender (core domain)

        # ---- RX: pack bytes into little-endian 32-bit words (core domain) ----------
        rx = mac_port.source
        packed = stream.Endpoint(eth_udp_user_description(32))
        idx = Signal(2)
        buf = Array(Signal(8, name=f"rawb{i}") for i in range(3))
        err = Signal()
        in_pkt = Signal()
        emit = Signal()
        self.comb += [
            emit.eq(rx.valid & ((idx == 3) | rx.last)),
            packed.valid.eq(emit),
            packed.last.eq(rx.last),
            packed.data.eq(Cat(
                Mux(idx == 0, rx.data, buf[0]),
                Mux(idx == 1, rx.data, Mux(idx > 1, buf[1], 0)),
                Mux(idx == 2, rx.data, Mux(idx > 2, buf[2], 0)),
                Mux(idx == 3, rx.data, 0))),
            packed.last_be.eq(Mux(rx.last, C(1, 4) << idx, 0)),
            packed.error.eq(Replicate(err | (rx.error != 0), 4)),
            packed.ip_address.eq(0), packed.src_port.eq(0), packed.dst_port.eq(0),
            packed.length.eq(0),
            rx.ready.eq(~emit | packed.ready),
        ]
        self.sync += If(rx.valid & rx.ready,
            in_pkt.eq(~rx.last),
            If(~in_pkt, peer.eq(rx.sender_mac)),
            If(emit,
                idx.eq(0), err.eq(0),
            ).Else(
                buf[idx[:2]].eq(rx.data),
                idx.eq(idx + 1),
                If(rx.error != 0, err.eq(1)),
            )
        )
        self.rx_cdc = rx_cdc = stream.ClockDomainCrossing(
            eth_udp_user_description(32), cd_from="sys", cd_to=cd)
        self.comb += [packed.connect(rx_cdc.sink), rx_cdc.source.connect(port.source)]

        # ---- TX: user words -> core domain -> bytes to the MAC ----------------------
        self.tx_cdc = tx_cdc = stream.ClockDomainCrossing(
            eth_udp_user_description(32), cd_from=cd, cd_to="sys")
        self.comb += port.sink.connect(tx_cdc.sink)
        s = tx_cdc.source
        tx = mac_port.sink
        oidx = Signal(2)
        last_byte = Signal()
        self.comb += [
            last_byte.eq(s.last & ((s.last_be == 0) & (oidx == 3) | (s.last_be >> oidx)[0])),
            tx.valid.eq(s.valid),
            tx.data.eq(Array(s.data[8*i:8*i+8] for i in range(4))[oidx]),
            tx.last.eq(last_byte),
            tx.last_be.eq(last_byte),
            tx.error.eq(0),
            tx.target_mac.eq(peer),
            tx.sender_mac.eq(mac_address),
            tx.ethernet_type.eq(ethertype),
            s.ready.eq(tx.ready & ((oidx == 3) | last_byte)),
        ]
        self.sync += If(tx.valid & tx.ready,
            oidx.eq(Mux((oidx == 3) | last_byte, 0, oidx + 1)))


class NetDispFrontMux(LiteXModule, AutoCSR):
    """a, b: LiteEthUDPUserPort-shaped (32-bit, same clock domain as this module).
    `port` is what the receiver connects to. Raw replies: ip_address == 0 -> b."""
    def __init__(self, a, b):
        self.port = port = LiteEthUDPUserPort(32)
        self.collisions = CSRStatus(32, description="Packets dropped because the other input was mid-packet.")

        out = port.source
        sel = Signal()                                 # 0: a, 1: b (while forwarding)
        busy = Signal()
        drop_a, drop_b, in_a, in_b = Signal(), Signal(), Signal(), Signal()
        first_a = Signal()
        first_b = Signal()
        take_a = Signal()
        take_b = Signal()
        self.comb += [
            a.source.ready.eq(1), b.source.ready.eq(1),     # never back-pressure LiteEth
            first_a.eq(a.source.valid & ~in_a),
            first_b.eq(b.source.valid & ~in_b),
            # a new packet is forwarded if nothing is (a wins a same-cycle tie)
            take_a.eq(first_a & ~busy),
            take_b.eq(first_b & ~busy & ~take_a),
        ]
        fwd_a = Signal()
        fwd_b = Signal()
        self.comb += [
            fwd_a.eq(a.source.valid & (take_a | (busy & ~sel & in_a & ~drop_a))),
            fwd_b.eq(b.source.valid & (take_b | (busy & sel & in_b & ~drop_b))),
            If(fwd_b,
                b.source.connect(out, omit={"valid", "ready"}),
            ).Else(
                a.source.connect(out, omit={"valid", "ready"}),
            ),
            out.valid.eq(fwd_a | fwd_b),
        ]
        self.sync += [
            If(a.source.valid,
                in_a.eq(~a.source.last),
                If(first_a, drop_a.eq(~take_a)),
            ),
            If(b.source.valid,
                in_b.eq(~b.source.last),
                If(first_b, drop_b.eq(~take_b)),
            ),
            If(take_a, sel.eq(0), busy.eq(~a.source.last)
            ).Elif(take_b, sel.eq(1), busy.eq(~b.source.last)
            ).Elif(fwd_a & a.source.last, busy.eq(0)
            ).Elif(fwd_b & b.source.last, busy.eq(0)),
            If((first_a & ~take_a) | (first_b & ~take_b),
                self.collisions.status.eq(self.collisions.status + ((first_a & ~take_a) + (first_b & ~take_b)))),
        ]

        # replies: route a whole packet by its ip_address (0 = raw)
        tx = port.sink
        to_b = Signal()
        self.comb += [
            to_b.eq(tx.ip_address == 0),
            tx.connect(a.sink, omit={"valid", "ready"}),
            tx.connect(b.sink, omit={"valid", "ready"}),
            a.sink.valid.eq(tx.valid & ~to_b),
            b.sink.valid.eq(tx.valid & to_b),
            tx.ready.eq(Mux(to_b, b.sink.ready, a.sink.ready)),
        ]
