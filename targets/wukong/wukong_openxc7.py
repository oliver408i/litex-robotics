#!/usr/bin/env python3
# Experimental: build litex-boards' qmtech_wukong target with openXC7.
# Works around three gaps without touching litex/litex-boards:
#   1. the target never passes --toolchain to its Platform;
#   2. LiteX parses "xc7a100t-2fgg676" into chipdb "xc7a100t" and passes the
#      non-canonical part string to fasm2frames/xc7frames2bit;
#   3. LiteX generates missing chipdbs with the old nextpnr-xilinx bbaexport.py,
#      which the himbaechel-based toolchain no longer ships.
# The nextpnr-xilinx shim takes --device from the chipdb basename, so the chipdb
# is named after the full part ($CHIPDB/xc7a100tfgg676-2.bin -> die xc7a100t.bin).
import os
import re
import sys

from litex.build.xilinx import yosys_nextpnr
from litex_boards.platforms import qmtech_wukong
from litex_boards.targets import qmtech_wukong as target

_Platform = qmtech_wukong.Platform

class Platform(_Platform):
    def __init__(self, *args, **kwargs):
        kwargs.setdefault("toolchain", "openxc7")
        _Platform.__init__(self, *args, **kwargs)

target.qmtech_wukong.Platform = Platform

# 6. V3's sdcard resource declares no pull-ups on CMD/DAT. With nothing holding
#    them up the core read CMD as constant 0: every command "succeeded" with an
#    all-zero response (CRC7 of zeros is 0). Add the FPGA's internal pull-ups.
#    openXC7 ignores `PULLUP TRUE` silently; it takes Vivado's other spelling,
#    `PULLTYPE PULLUP` (checked in the FASM).
from litex.build.generic_platform import IOStandard, Misc, Pins, Subsignal

def _sd_pullups(io):
    out = []
    for res in io:
        if res[0] == "sdcard":
            res = tuple(
                Subsignal(s.name, *s.constraints, Misc("PULLTYPE=PULLUP"))
                if isinstance(s, Subsignal) and s.name in ("cmd", "data") else s
                for s in res)
        out.append(res)
    return out

qmtech_wukong._io_v3[:] = _sd_pullups(qmtech_wukong._io_v3)

def canonical_part(device):
    # xc7a100t-2fgg676 -> xc7a100tfgg676-2 (prjxray-db naming).
    m = re.fullmatch(r"(xc7[aksz]\d+t?)-(\w+?)([a-z]+\d+)", device)
    return f"{m.group(1)}{m.group(3)}-{m.group(2)}" if m else device

T = yosys_nextpnr.XilinxYosysNextpnrToolchain

T.device = property(lambda self: canonical_part(self.platform.device))

from litex.build import nextpnr_wrapper as _npw
_npw_init = _npw.NextPNRWrapper.__init__
def _npw_init_seed(self, *a, **kw):
    if os.environ.get("SEED"):
        kw["seed"] = int(os.environ["SEED"])
    _npw_init(self, *a, **kw)
_npw.NextPNRWrapper.__init__ = _npw_init_seed

def _check_properties(self):
    part = canonical_part(self.platform.device)
    die  = re.match(r"xc7[aksz]\d+t?", part).group(0)
    self.dbpart     = part
    self._xc7family = self.xc7_family_map[part[3]]
    chipdb_dir = os.environ["CHIPDB"]
    link = os.path.join(chipdb_dir, part + ".bin")
    if not os.path.exists(link):
        if not os.path.exists(os.path.join(chipdb_dir, die + ".bin")):
            sys.exit(f"missing {chipdb_dir}/{die}.bin; generate it with xilinx_gen.py --device {die}")
        os.symlink(die + ".bin", link)
    # LiteX runs nextpnr single-threaded. Linux SoC (vexriscv_smp + DDR3 + Eth
    # + SD + HDMI), 2026-10-29: Router2 837 s -> 62 s, PnR ~15.5 -> 2.2 min, same
    # Fmax. Unlike the i9 (ECP5), Router2 converges here, so it stays.
    # 7. Fix ILOGIC clock pips on top-of-bank SING I/O tiles before packing
    #    (see fasm_sing_fix.py). Runs as part of the pre-packer command.
    fix = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fasm_sing_fix.py")
    if not self._pre_packer_cmd[0].startswith("python3"):
        self._pre_packer_cmd = [f"python3 {fix} && " + self._pre_packer_cmd[0]]
    if "--threads" not in self._pnr_opts:
        self._pnr_opts += f" --threads {len(os.sched_getaffinity(0))} --parallel-refine "  # = run.sh BUILD_CPUS
    # SEED=n: nextpnr placer seed (LiteX default 1). Router2 overuse can climb
    # instead of converging for one placement; a different seed is the retry.
    # (self.seed is ignored: LiteX hands the seed to NextPNRWrapper as a kwarg from
    # --nextpnr-seed, so every build before 2026-12-05 ran --seed 1; patched below)
    # 9. FP_KEEP_CPU=1: keep VexiiRiscv as its own hierarchy level so every CPU
    #    cell reaches nextpnr named VexiiRiscv.<...>. Flattened, abc's LUTs keep
    #    no trace of their module (only FFs/DSPs keep `src`), so a floorplan
    #    region could not select the CPU's logic. LiteX reads Verilog with -defer,
#    so elaborate (hierarchy -top) first or the module is still $abstract\...
#    and the setattr pattern matches nothing.
    if os.environ.get("FP_KEEP_CPU") == "1":
        from litex.build.yosys_wrapper import YosysWrapper
        tmpl = self._yosys_template or list(YosysWrapper._default_template)
        if not any("keep_hierarchy" in l for l in tmpl):
            self._yosys_template = [
                "hierarchy -top {build_name}\n"
                "setattr -mod -set keep_hierarchy 1 VexiiRiscvLitex_*\n" + l
                if l.startswith("synth_") else l
                for l in tmpl]

T._check_properties = _check_properties

# 4. VideoS7HDMI10to1Serializer ties the master OSERDESE2's unused SHIFTOUT1/2
#    outputs to 0; Vivado accepts it, yosys errors on an output driven by a
#    constant. Leave them unconnected instead.
from migen.fhdl import specials

_Instance_init = specials.Instance.__init__

def _Instance_init_fixed(self, of, *items, **kwargs):
    if of == "OSERDESE2":
        kwargs = {k: v for k, v in kwargs.items()
                  if not (k.startswith("o_SHIFTOUT") and isinstance(v, int))}
    _Instance_init(self, of, *items, **kwargs)

specials.Instance.__init__ = _Instance_init_fixed

# 5. The target calls add_etherbone() without buffer_depth, so it gets LiteX's
#    16 words. A burst longer than the buffer deadlocks the whole LiteEth stack
#    (stops answering ICMP; CPU unaffected). Seen on hw 2026-11-10: 64-word
#    burst read wedged it. Same fix and value as the i9 (gateware/soc_features.py).
from litex.soc.integration.soc import LiteXSoC

_add_etherbone = LiteXSoC.add_etherbone

def _add_etherbone_deep(self, *args, buffer_depth=int(os.environ.get("EB_DEPTH", 256)), **kwargs):
    # ETHMAC=1: LiteEth "hybrid" -- Etherbone stays in hardware at its own
    # MAC/IP, and the CPU also gets a LiteEth MAC (Linux eth0, BIOS netboot).
    # Hybrid runs the core in sys; at the default 8-bit width that is 75 MB/s at
    # 75 MHz < 125 MB/s gigabit line rate, so every RX frame overran (2026-11-10:
    # no ARP replies on either IP, Linux eth0 up but deaf). 32-bit = sys datapath.
    if os.environ.get("ETHMAC") == "1":
        kwargs.setdefault("with_ethmac", True)
        kwargs.setdefault("data_width", 32)
        kwargs.setdefault("ethmac_local_ip", os.environ.get("ETHMAC_IP", "192.168.0.52"))
        kwargs.setdefault("ethmac_remote_ip", os.environ.get("ETHMAC_REMOTE", "192.168.0.27"))
    return _add_etherbone(self, *args, buffer_depth=buffer_depth, **kwargs)

LiteXSoC.add_etherbone = _add_etherbone_deep

# 8. With VexiiRiscv --with-coherent-dma, main_ram is reachable only through the
#    CPU (its memory port, and the coherent DMA bus into it); it is not a slave
#    on the main Wishbone bus. Etherbone is a main-bus master, so its DDR3
#    accesses hit nothing: reads return 0xffffffff and a stream of writes
#    wedges the bus (2026-11-10). Bridge a main-bus main_ram slave into the DMA
#    bus so other masters reach DDR3 through the same coherent path as DMA.
#    OPT-IN (EB_DDR_BRIDGE=1): with the bridge the router diverged twice (router2
#    overuse climbing, router1 ~2+ h) while the same SoC without it routed in
#    2.3 min. Only needed to upload into DDR3 over Etherbone; SD boot replaces that.
from litex.soc.interconnect import wishbone

_base_init = target.BaseSoC.__init__

def _base_init_bridged(self, *args, **kwargs):
    _base_init(self, *args, **kwargs)
    if os.environ.get("EB_DDR_BRIDGE") == "1" and hasattr(self, "dma_bus") \
            and "main_ram" in self.bus.regions and "main_ram" not in self.bus.slaves:
        bridge = wishbone.Interface(data_width=self.bus.data_width,
                                    address_width=self.bus.address_width,
                                    addressing="word")
        self.dma_bus.add_master(name="main_ram_bridge", master=bridge)
        self.bus.add_slave(name="main_ram", slave=bridge)

target.BaseSoC.__init__ = _base_init_bridged

# 10. SDR_MAIN=1: V3 also carries a 32 MB 16-bit SDR SDRAM on banks 14/15
#     (3.3 V), absent from litex-boards (on V2 these pins were the JP2 header).
#     Pinout from the V3 schematic (U1C/U1D). Replaces the DDR3 as main_ram so
#     BIOS mem_test exercises it directly. GENSDRPHY full rate; on 7-series its
#     SDRInput/SDROutput lower to IDDR/ODDR in the IOB, so pad timing is fixed.
#     SDRAM clock = ODDR of a phase-shifted sys (SDR_PHASE degrees, default 75),
#     CAS latency SDR_CL (default 3). Measured @100 MHz (2026-11-11): CL2 90deg
#     8% data errors (write AND read: 2.5 ns setup at the chip, read data lands
#     at the capture edge); 0/135/180/270 ~100%; CL2 60, CL3 60/75/90 all pass.
#     CL3 75: 3x 32 MB mem_test + 1 MB random over Etherbone clean, 57/62 MiB/s.
#     Module: SDR_MODULE (default W9825G6KH6, 4 banks x 8192 rows x 512 cols).
if os.environ.get("SDR_MAIN") == "1":
    from migen import ClockDomain, ClockSignal
    from litex.build.generic_platform import Pins, IOStandard
    from litex.build.io import DDROutput
    from litedram import modules as _dram_modules
    from litedram.phy import GENSDRPHY

    qmtech_wukong._io_v3 += [
        ("sdram_clock", 0, Pins("G22"), IOStandard("LVCMOS33")),
        ("sdram", 0,
            Subsignal("a", Pins(
                "R26 P25 P26 N26 M24 M22 L24 L23 "
                "L22 K21 R25 K22 J21")),
            Subsignal("ba",    Pins("M25 M26")),
            Subsignal("cs_n",  Pins("L25")),
            Subsignal("cke",   Pins("H22")),
            Subsignal("ras_n", Pins("K26")),
            Subsignal("cas_n", Pins("K25")),
            Subsignal("we_n",  Pins("J26")),
            Subsignal("dq", Pins(
                "D25 D26 E25 E26 F25 G25 G26 H26 "
                "J24 J23 H24 H23 G24 F24 F23 E23")),
            Subsignal("dm", Pins("J25 K23")),
            IOStandard("LVCMOS33"), Misc("SLEW=FAST"),
        ),
    ]

    _crg_init = target._CRG.__init__

    def _crg_init_sdr(self, platform, speed_grade, sys_clk_freq, *args, **kwargs):
        _crg_init(self, platform, speed_grade, sys_clk_freq, *args, **kwargs)
        self.cd_sys_ps = ClockDomain(reset_less=True)
        self.pll.create_clkout(self.cd_sys_ps, sys_clk_freq,
                               phase=float(os.environ.get("SDR_PHASE") or 75))
        self.specials += DDROutput(1, 0, platform.request("sdram_clock"), ClockSignal("sys_ps"))

    target._CRG.__init__ = _crg_init_sdr

    # The target hard-codes A7DDRPHY(platform.request("ddram")) + MT41K128M16.
    # Swap both names in its module namespace; "ddram" is never requested.
    class _SDRPhyShim:
        @staticmethod
        def A7DDRPHY(pads, memtype, nphases, sys_clk_freq):
            cl = int(os.environ.get("SDR_CL") or 3)
            return GENSDRPHY(_SDRPhyShim.platform.request("sdram"), sys_clk_freq=sys_clk_freq, cl=cl)

    target.s7ddrphy = _SDRPhyShim
    _sdr_module = getattr(_dram_modules, os.environ.get("SDR_MODULE") or "W9825G6KH6")
    target.MT41K128M16 = lambda clk_freq, rate: _sdr_module(clk_freq, "1:1")

    _Platform_request = Platform.request

    def _request(self, name, *args, **kwargs):
        _SDRPhyShim.platform = self
        if name == "ddram":
            return None
        return _Platform_request(self, name, *args, **kwargs)

    Platform.request = _request

# 11. Console mirrored onto J12 (40-pin header, bank 13) for the CH347's UART:
#     pin 1 GND, pin 3 = U14 FPGA TX, pin 5 = U15 FPGA RX (pin 2 is VIN -- keep
#     clear). TX drives both the CH340 pins and J12; RX = AND of both (UART idles
#     high; the J12 RX has a pull-up so it idles high when unwired). Either
#     adapter works without a rebuild. On by default; UART_J12=0 disables.
# 13. ...and onto a JTAG UART (BSCANE2 chain 2; jtagbone = 1, CPU debug = 4), so
#     the CH347's JTAG alone gives console + bus + CPU debug. The UART core sees
#     one PHY: TX bytes go to the pins and are offered to the JTAG PHY in the
#     same cycle -- if no host drains JTAG its FIFO fills and bytes are DROPPED
#     there, never stalling the console. RX: pins first, else JTAG. On by
#     default; JTAG_UART=0 disables. Host: litex_term --jtag --jtag-chain 2
#     (through the patched stream Tcl, see tools/litex_jtag_server.py).
from migen import If, Record
from litex.gen import LiteXModule
from litex.soc.interconnect import stream as _stream

UART_J12  = os.environ.get("UART_J12", "1") != "0"
JTAG_UART = os.environ.get("JTAG_UART", "1") != "0"

if UART_J12:
    qmtech_wukong._io_v3 += [
        ("serial_j12", 0,
            Subsignal("tx", Pins("U14")),
            Subsignal("rx", Pins("U15"), Misc("PULLTYPE=PULLUP")),
            IOStandard("LVCMOS33")),
    ]

class _SecTx:
    # The secondary PHY as the fan sees it: TX into the FIFO, RX straight out.
    def __init__(self, sink, source):
        self.sink, self.source = sink, source

class _ConsoleFanPHY(LiteXModule):
    # secondary_fifo: buffer in front of the secondary's TX. JTAGPHY alone holds
    # only a few bytes; the host polls ~1 ms apart and 115200 baud is ~11 B/ms,
    # so without it the JTAG console lost most of every line (2026-11-11:
    # "Ident: LiteX SoC on QMTECH..." arrived as "IdentteX SoC Board...").
    def __init__(self, primary, secondary, secondary_fifo=1024):
        self.sink   = sink   = _stream.Endpoint([("data", 8)])
        self.source = source = _stream.Endpoint([("data", 8)])
        if secondary_fifo:
            self.secondary_fifo = fifo = _stream.SyncFIFO([("data", 8)], secondary_fifo, buffered=True)
            self.comb += fifo.source.connect(secondary.sink)
            secondary = _SecTx(fifo.sink, secondary.source)
        self.comb += [
            # TX: primary paces the stream; secondary gets a copy or drops it.
            primary.sink.valid.eq(sink.valid),
            primary.sink.data.eq(sink.data),
            sink.ready.eq(primary.sink.ready),
            secondary.sink.valid.eq(sink.valid & primary.sink.ready),
            secondary.sink.data.eq(sink.data),
            # RX: primary first.
            If(primary.source.valid,
                source.valid.eq(1), source.data.eq(primary.source.data),
                primary.source.ready.eq(source.ready),
            ).Else(
                source.valid.eq(secondary.source.valid), source.data.eq(secondary.source.data),
                secondary.source.ready.eq(source.ready),
            ),
        ]

_add_uart = LiteXSoC.add_uart

def _add_uart_console(self, name="uart", uart_name="serial", uart_pads=None,
                      baudrate=115200, fifo_depth=16, **kwargs):
    if uart_name != "serial" or uart_pads is not None or not (UART_J12 or JTAG_UART):
        return _add_uart(self, name=name, uart_name=uart_name, uart_pads=uart_pads,
                         baudrate=baudrate, fifo_depth=fifo_depth, **kwargs)
    from litex.soc.cores.uart import UART, UARTPHY
    from litex.soc.cores.jtag import JTAGPHY
    pads = self.platform.request("serial")
    if UART_J12:
        j12  = self.platform.request("serial_j12")
        both = Record([("tx", 1), ("rx", 1)])
        self.comb += [pads.tx.eq(both.tx), j12.tx.eq(both.tx), both.rx.eq(pads.rx & j12.rx)]
        pads = both
    phy = UARTPHY(pads, clk_freq=self.sys_clk_freq, baudrate=baudrate)
    if JTAG_UART:
        self.submodules.uart_phy_pins = phy
        self.submodules.uart_phy_jtag = jphy = JTAGPHY(device=self.platform.device,
                                                        platform=self.platform, chain=2)
        phy = _ConsoleFanPHY(phy, jphy)
    self.add_module(name=f"{name}_phy", module=phy)
    self.add_module(name=name, module=UART(phy, tx_fifo_depth=fifo_depth, rx_fifo_depth=fifo_depth))
    if self.irq.enabled:
        self.irq.add(name, use_loc_if_exists=True)
    else:
        self.add_constant("UART_POLLING", check_duplicate=False)

LiteXSoC.add_uart = _add_uart_console

# 12. --with-jtag-instruction: LiteX wires VexiiRiscv's tunneled debug port to a
#     BSCAN only on Efinix. Hook it to a BSCANE2 on USER4 (JTAG_CHAIN 4, IR 0x23),
#     which is what OpenOCD's `riscv use_bscan_tunnel 6 1` drives by default, so
#     gdb reaches the CPU through the FPGA's own JTAG port (CH347). jtagbone keeps
#     chain 1. TCK goes through a BUFG: it clocks the debug module's JTAG domain.
_base_init_jtag = target.BaseSoC.__init__

def _base_init_cpu_jtag(self, *args, **kwargs):
    _base_init_jtag(self, *args, **kwargs)
    # SDCARD_CLK=<Hz>: BIOS SD operating clock (liblitesdcard defaults to 25 MHz,
    # ifndef-guarded; generated/soc.h is included first so this wins). Measured
    # 2026-11-23 on the RV64 50 MHz build: ACMD41 times out at 25 MHz, answers at
    # 12.5 MHz. The BIOS retries ACMD41 1000x silently, which looks like a hang.
    if os.environ.get("SDCARD_CLK"):
        self.add_constant("SDCARD_CLK_FREQ", int(float(os.environ["SDCARD_CLK"])))
    cpu = getattr(self, "cpu", None)
    if cpu is not None and hasattr(cpu, "jtag_enable") and hasattr(cpu, "jtag_capture"):
        from migen import Signal, Instance
        tck = Signal()
        self.specials += [
            Instance("BSCANE2", p_JTAG_CHAIN=4,
                o_TCK=tck, o_SEL=cpu.jtag_enable, o_CAPTURE=cpu.jtag_capture,
                o_SHIFT=cpu.jtag_shift, o_UPDATE=cpu.jtag_update, o_RESET=cpu.jtag_reset,
                o_TDI=cpu.jtag_tdi, i_TDO=cpu.jtag_tdo),
            Instance("BUFG", i_I=tck, o_O=cpu.jtag_clk),
        ]

target.BaseSoC.__init__ = _base_init_cpu_jtag

# 14. VIDEO_TIMING=<LiteX timing name> (e.g. 1280x720@60Hz): the target's main()
#     never passes video_timing, so --with-video-terminal/-framebuffer were stuck
#     at the BaseSoC default 640x480@60Hz.
#     Extra mode: the 7" RTD2513A panel's EDID native DTD (1024x600@59.85,
#     49 MHz, htot 1312 fp 40 sync 104, vtot 624 fp 3 sync 6). Its range limits
#     are H 30-40 kHz / pix <= 50 MHz, so it rejects 720p.
from litex.soc.cores.video import video_timings as _video_timings
_video_timings.setdefault("1024x600@60Hz", {
    "pix_clk": 49e6,
    "h_active": 1024, "h_blanking": 288, "h_sync_offset": 40, "h_sync_width": 104,
    "v_active": 600,  "v_blanking": 24,  "v_sync_offset": 3,  "v_sync_width": 6,
})

if os.environ.get("VIDEO_TIMING"):
    _base_init_vt = target.BaseSoC.__init__

    def _base_init_video_timing(self, *args, **kwargs):
        kwargs.setdefault("video_timing", os.environ["VIDEO_TIMING"])
        _base_init_vt(self, *args, **kwargs)

    target.BaseSoC.__init__ = _base_init_video_timing

# 15. HDMI DDC + HPD (default ON when a video PHY exists, HDMI_DDC=0 disables):
#     VideoS7HDMIPHY only drives the TMDS pairs; SCL/SDA/HPD were left unconnected,
#     so EDID could not be read. Add a bit-banged I2CMaster named "i2c" (the BIOS
#     then has i2c_scan / i2c_read; EDID = 7-bit 0x50) and HPD as a GPIOIn.
#     Internal pull-ups on SCL/SDA in case the board has none on the FPGA side.
if os.environ.get("HDMI_DDC", "1") != "0":
    for _i, _res in enumerate(qmtech_wukong._io_common):
        if _res[0] == "hdmi_out":
            qmtech_wukong._io_common[_i] = tuple(
                Subsignal(s.name, *s.constraints, Misc("PULLTYPE=PULLUP"))
                if isinstance(s, Subsignal) and s.name in ("scl", "sda") else s
                for s in _res)

    _VideoPHY = target.VideoS7HDMIPHY

    class _VideoPHYKeepPads(_VideoPHY):
        def __init__(self, pads, *args, **kwargs):
            _VideoPHY.__init__(self, pads, *args, **kwargs)
            self.hdmi_pads = pads

    target.VideoS7HDMIPHY = _VideoPHYKeepPads

    _base_init_ddc = target.BaseSoC.__init__

    def _base_init_hdmi_ddc(self, *args, **kwargs):
        _base_init_ddc(self, *args, **kwargs)
        phy = getattr(self, "videophy", None)
        if phy is not None and hasattr(phy, "hdmi_pads"):
            from litex.soc.cores.gpio import GPIOIn
            p = phy.hdmi_pads
            if os.environ.get("DDC_HW", "1") != "0":
                # 15b (2026-12-04): hardware I2C byte engine on the DDC pins instead of
                # the bit-banged master. Bit-banging over Etherbone through the RV2 bridge
                # costs ~2 ms per SCL edge, so the scaler's SMBus-style timeout killed
                # DDC/CI; here software queues byte ops (START / WRITE / READ+ACK / STOP)
                # and polls idle. Wishbone slave "ddc" at 0x82000000:
                #   +0 xfer: write data[7:0] ack[8] read[9] write[10] start[11] stop[12];
                #            read  data[7:0] ack[8] (slave ACKed the last write) idle[13]
                #   +4 config: clock divider, SCL period = 2*(div+1) sys clocks
                # Used via NetDisplayRx REGSEQ (one UDP packet per DDC/CI message).
                from litex.soc.cores.i2c import I2CMaster as _HWI2C
                from litex.soc.integration.soc import SoCRegion
                self.ddc = _HWI2C(pads=p)
                self.bus.add_slave(name="ddc", slave=self.ddc.bus,
                                   region=SoCRegion(origin=0x82000000, size=0x10, cached=False))
            else:
                from litex.soc.cores.bitbang import I2CMaster
                self.i2c = I2CMaster(pads=p)
            self.hdmi_hpd = GPIOIn(p.hdp)

    target.BaseSoC.__init__ = _base_init_hdmi_ddc

# 16. Video framebuffer fixes + diagnostics (default ON, VIDEO_FB_PATCH=0 disables):
#   a) LiteX's 32 bpp framebuffer is really XBGR (r = bits 0-7, b = 16-23); swap
#      r/b on the way to the PHY so memory is standard XRGB8888 (LVGL, host tools).
#   b) Probe at the PHY input, pixel clock domain, latched once per frame (on the
#      falling edge of vsync): sum and rotate-xor hash of every active pixel (as
#      XRGB), active pixel count, frame counter, and cycles where the framebuffer
#      had no valid data during de (underflow). CSRs fb_probe_* (multi-bit values
#      crossed with MultiReg; they change once per frame, so read twice to confirm).
if os.environ.get("VIDEO_FB_PATCH", "1") != "0":
    from migen import Signal, Cat, If
    from migen.genlib.cdc import MultiReg
    from litex.soc.interconnect.csr import AutoCSR, CSRStatus
    from litex.soc.cores.video import video_data_layout

    class _FBProbe(LiteXModule, AutoCSR):
        def __init__(self, ep, underflow, cd):
            self.sum       = CSRStatus(32, description="Sum of active XRGB pixels, last frame.")
            self.hash      = CSRStatus(32, description="Rotate-xor hash of active pixels, last frame.")
            self.pixels    = CSRStatus(32, description="Active pixels, last frame.")
            self.frames    = CSRStatus(32, description="Frame counter.")
            self.underflow = CSRStatus(32, description="Cycles with de and no valid fb data, last frame.")
            acc_sum, acc_hash, acc_pix, acc_uf = (Signal(32) for _ in range(4))
            l_sum, l_hash, l_pix, l_uf, frames = (Signal(32) for _ in range(5))
            vs_d = Signal()
            pix  = Signal(32)
            sync = getattr(self.sync, cd)
            self.comb += pix.eq(Cat(ep.b, ep.g, ep.r))
            sync += [
                vs_d.eq(ep.vsync),
                If(ep.de,
                    acc_sum.eq(acc_sum + pix),
                    acc_hash.eq(Cat(acc_hash[31], acc_hash[:31]) ^ pix),
                    acc_pix.eq(acc_pix + 1),
                    If(underflow, acc_uf.eq(acc_uf + 1)),
                ),
                If(vs_d & ~ep.vsync,
                    l_sum.eq(acc_sum), l_hash.eq(acc_hash), l_pix.eq(acc_pix), l_uf.eq(acc_uf),
                    frames.eq(frames + 1),
                    acc_sum.eq(0), acc_hash.eq(0), acc_pix.eq(0), acc_uf.eq(0),
                ),
            ]
            for sig, csr in ((l_sum, self.sum), (l_hash, self.hash), (l_pix, self.pixels),
                             (frames, self.frames), (l_uf, self.underflow)):
                self.specials += MultiReg(sig, csr.status)

    # 17. DAU + page flip (default ON with the framebuffer, DAU=0 disables).
    #   a) The fb DMA's base CSR (video_framebuffer_dma_base) is latched into the
    #      address generator only when the DMA is disabled or has just issued the last
    #      read of a frame, so a write = "show this buffer from the next frame on",
    #      never a torn frame. video_framebuffer_dma_base_active reads back the base
    #      in use: firmware polls it to know the flip happened and the old buffer is
    #      free. The DMA reads ahead of scanout by the FIFO depth, so the latch is a
    #      few lines before the visible frame ends -- still exactly per frame.
    #   b) gateware/dau.py (fpga-mcu repo, mounted read-only by run.sh): 2D blitter
    #      for LVGL's XRGB8888 blend ops on three LiteDRAM crossbar ports.
    _DAU_ON = os.environ.get("DAU", "1") != "0"

    def _dma_add_csr_flip(self, default_base=0, default_length=0, default_enable=0,
                          default_loop=0):
        from migen import Signal, If, Mux
        from migen.genlib.fsm import FSM, NextState, NextValue
        from migen import ResetInserter, log2_int
        from litex.soc.interconnect.csr import CSRStorage, CSRStatus
        self._base        = CSRStorage(32, reset=default_base)
        self._length      = CSRStorage(32, reset=default_length)
        self._enable      = CSRStorage(reset=default_enable)
        self._done        = CSRStatus()
        self._loop        = CSRStorage(reset=default_loop)
        self._offset      = CSRStatus(32)
        self._base_active = CSRStatus(32, description="Base address the scanout is using (flip done when it matches base).")

        shift    = log2_int(self.port.data_width//8)
        base_act = Signal(32, reset=default_base)
        base     = Signal(self.port.address_width)
        offset   = Signal(self.port.address_width)
        length   = Signal(self.port.address_width)
        self.comb += self.enable.eq(self._enable.storage)
        self.comb += base.eq(base_act[shift:])
        self.comb += length.eq(self._length.storage[shift:])
        self.comb += self._offset.status.eq(offset)
        self.comb += self._base_active.status.eq(base_act)
        # Hardware flip requests (fix #20, NetDisplayRx): hw_flip_req/hw_flip_base. A
        # hardware flip takes over the base until software writes the base CSR again.
        self.hw_flip_req  = Signal()
        self.hw_flip_base = Signal(32)
        hw_mode, hw_base = Signal(), Signal(32)
        self.sync += [
            If(self._base.re, hw_mode.eq(0)
            ).Elif(self.hw_flip_req, hw_mode.eq(1), hw_base.eq(self.hw_flip_base)),
        ]
        next_base = Signal(32)
        self.comb += next_base.eq(Mux(self.hw_flip_req, self.hw_flip_base,
                                      Mux(hw_mode, hw_base, self._base.storage)))
        self.sync += If(~self._enable.storage |
                        (self.sink.valid & self.sink.ready & self.sink.last),
                        base_act.eq(next_base))

        fsm = FSM(reset_state="IDLE")
        fsm = ResetInserter()(fsm)
        self.submodules.fsm = fsm
        self.comb += fsm.reset.eq(~self._enable.storage)
        fsm.act("IDLE",
            NextValue(offset, 0),
            NextState("RUN"),
        )
        fsm.act("RUN",
            self.sink.valid.eq(1),
            self.sink.last.eq(offset == (length - 1)),
            self.sink.address.eq(base + offset),
            If(self.sink.ready,
                NextValue(offset, offset + 1),
                If(self.sink.last,
                    If(self._loop.storage,
                        NextValue(offset, 0)
                    ).Else(
                        NextState("DONE")
                    )
                )
            )
        )
        fsm.act("DONE", self._done.status.eq(1))

    _add_vfb = LiteXSoC.add_video_framebuffer

    def _add_video_framebuffer_patched(self, name="video_framebuffer", phy=None,
                                       clock_domain="sys", **kwargs):
        from litex.soc.interconnect import stream
        # c) openXC7 BRAM bug #3 (2026-11-30, fb_probe-proven): LiteX's default 64 KB
        #    fb FIFO (4096 x 128) maps to 15 RAMB36 TDP 9-bit; their 9th (parity) bit
        #    reads back wrong for part of the address space -> bits 9k+8 of the
        #    128-bit word cleared in ~1/8 of pixels = drifting vertical lines on HDMI.
        #    16 KB (1024 deep) maps to 36-bit mode instead. VIDEO_FB_FIFO overrides.
        kwargs.setdefault("fifo_depth", int(os.environ.get("VIDEO_FB_FIFO") or 16384))
        ep = stream.Endpoint(video_data_layout)
        # 17a: page flip -- build the fb DMA with a base register that only takes
        # effect at a frame boundary (see _dma_add_csr_flip).
        from litedram.frontend import dma as _dma
        _orig_add_csr = _dma.LiteDRAMDMAReader.add_csr
        if _DAU_ON:
            _dma.LiteDRAMDMAReader.add_csr = _dma_add_csr_flip
        try:
            _add_vfb(self, name=name, phy=ep, clock_domain=clock_domain, **kwargs)
        finally:
            _dma.LiteDRAMDMAReader.add_csr = _orig_add_csr
        sink = phy if isinstance(phy, stream.Endpoint) else phy.sink
        pre = stream.Endpoint(video_data_layout)                   # XRGB, before the overlay
        self.comb += [
            pre.valid.eq(ep.valid), ep.ready.eq(pre.ready),
            pre.hsync.eq(ep.hsync), pre.vsync.eq(ep.vsync), pre.de.eq(ep.de),
            pre.r.eq(ep.b), pre.g.eq(ep.g), pre.b.eq(ep.r),         # XBGR -> XRGB
        ]
        # 18. Second hardware layer (default ON, VIDEO_OVERLAY=0 disables): fpga-mcu
        #     gateware/video_overlay.py, an ARGB8888 window alpha-blended over the
        #     framebuffer on its way to the PHY (CSRs video_overlay_*), own DRAM port.
        #     fb_probe stays on the pre-overlay stream so fb_probe.py still compares
        #     against DDR3.
        if os.environ.get("VIDEO_OVERLAY", "1") != "0":
            import sys as _sys
            _sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu")
            from gateware.video_overlay import VideoOverlay
            self.video_overlay = VideoOverlay(self.sdram.crossbar.get_port(mode="read"),
                                              clock_domain=clock_domain)
            self.comb += [pre.connect(self.video_overlay.sink),
                          self.video_overlay.source.connect(sink)]
        else:
            self.comb += pre.connect(sink)
        vfb = getattr(self, name)
        self.fb_probe = _FBProbe(pre, vfb.underflow, clock_domain)
        # 17b: DAU 2D blitter on its own crossbar ports (two read, one write).
        if _DAU_ON:
            import sys as _sys
            _sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu")
            from gateware.dau import DAU
            xb = self.sdram.crossbar
            self.dau = DAU(xb.get_port(mode="read"), xb.get_port(mode="read"),
                           xb.get_port(mode="write"))

    LiteXSoC.add_video_framebuffer = _add_video_framebuffer_patched

# 21. SBC link pins (Orange Pi RV2 wiring 2026-12-02). V14 carries the RV2's GND wire
#     (it landed on an I/O pin): drive it low as an extra ground return next to the
#     SPI wires (CLK U16, MISO V17, MOSI W18 -- not used yet). SBC_GND_PIN=0 disables.
if os.environ.get("SBC_GND_PIN", "1") != "0":
    qmtech_wukong._io_v3 += [("sbc_gnd", 0, Pins("V14"), IOStandard("LVCMOS33"), Misc("DRIVE=16"))]
    _base_init_gnd = target.BaseSoC.__init__

    def _base_init_sbc_gnd(self, *args, **kwargs):
        _base_init_gnd(self, *args, **kwargs)
        self.comb += self.platform.request("sbc_gnd").eq(0)

    target.BaseSoC.__init__ = _base_init_sbc_gnd

# 22. SPI control plane from the SBC (default ON, SBC_SPI=0 disables): fpga-mcu
#     gateware/spi_ctl.py on the RV2's SPI3 wires (CLK U16, MOSI W18, MISO V17; no chip
#     select -> self-delimiting frames + idle-timeout resync). Its own REGSEQ engine and
#     bus master, so slow control (DDC/CI) never blocks the network data path. SPI mode
#     0, <= ~10 MHz (pins oversampled at sys clock). CSRs spictl_*.
if os.environ.get("SBC_SPI", "1") != "0":
    qmtech_wukong._io_v3 += [("sbc_spi", 0,
        Subsignal("sck",  Pins("U16")),
        Subsignal("mosi", Pins("W18")),
        Subsignal("miso", Pins("V17")),
        IOStandard("LVCMOS33"))]
    _base_init_spi = target.BaseSoC.__init__

    def _base_init_sbc_spi(self, *args, **kwargs):
        _base_init_spi(self, *args, **kwargs)
        import sys as _sys
        _sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu")
        from gateware.spi_ctl import SPICtl
        self.spictl = SPICtl(self.platform.request("sbc_spi"),
                             idle_cycles=int(self.sys_clk_freq * 20e-6))
        self.bus.add_master(name="spictl", master=self.spictl.wb)

    target.BaseSoC.__init__ = _base_init_sbc_spi

# 20. Network display receiver (default ON with Etherbone + framebuffer, NETDISP=0
#     disables): fpga-mcu gateware/netdisp.py on UDP port NETDISP_PORT (5000) of
#     Etherbone's LiteEth core, 32-bit in sys (own "netdisp" domain so the core's
#     sys->eth_rx renaming does not apply), own DRAM write port. Writes pixel runs into
#     buffer 0 (framebuffer base) or 1 (+0x300000) and drives the fix #17a flip latch.
if os.environ.get("NETDISP", "1") != "0":
    _base_init_nd = target.BaseSoC.__init__

    def _base_init_netdisp(self, *args, **kwargs):
        _base_init_nd(self, *args, **kwargs)
        ec = getattr(self, "ethcore_etherbone", None)
        vfb = getattr(self, "video_framebuffer", None)
        if ec is None or vfb is None or not hasattr(vfb.dma, "hw_flip_req"):
            return
        import sys as _sys
        _sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu")
        from gateware.netdisp import NetDisplayRx
        from migen import ClockDomain, ClockSignal, ResetSignal
        self.cd_netdisp = ClockDomain("netdisp")
        self.comb += [self.cd_netdisp.clk.eq(ClockSignal("sys")),
                      self.cd_netdisp.rst.eq(ResetSignal("sys"))]
        port = ec.udp.crossbar.get_port(int(os.environ.get("NETDISP_PORT") or 5000), dw=32, cd="netdisp")
        # Raw EtherType path (NETDISP_RAW=0 disables): the same packets straight after the
        # Ethernet header, EtherType 0x88B5, from a MAC crossbar port. The adapter lives
        # INSIDE the Ethernet core (its "sys" = eth_rx after LiteX's renaming), CDC to
        # netdisp; a packet-level mux merges both paths in front of the receiver.
        if os.environ.get("NETDISP_RAW", "1") != "0":
            from gateware.rawether import RawEthPort, NetDispFrontMux, ETHERTYPE_NETDISP
            raw = RawEthPort(ec.mac.crossbar.get_port(ETHERTYPE_NETDISP, dw=8),
                             mac_address=int(os.environ.get("ETH_MAC") or "0x10e2d5000000", 0),
                             cd="netdisp")
            ec.add_module(name="netdisp_raw", module=raw)
            self.netdisp_mux = NetDispFrontMux(port, raw.port)
            port = self.netdisp_mux.port
        dma = vfb.dma
        _v = lambda x: int(getattr(x, "value", x))          # Constant or plain int
        fb0 = _v(dma._base.storage.reset)
        hres = _v(self.constants["VIDEO_FRAMEBUFFER_HRES"])
        self.netdisp = NetDisplayRx(port, self.sdram.crossbar.get_port(mode="write"),
                                    dma._base_active.status, fb0=fb0, fb1=fb0 + 0x300000,
                                    stride=hres * 4,
                                    # receive buffer in 32-bit words (2048 = 8 KB, ~65 us at
                                    # line rate; 1024 dropped ~3 packets per benchmark run)
                                    depth=int(os.environ.get("NETDISP_DEPTH") or 2048))
        self.comb += [dma.hw_flip_req.eq(self.netdisp.flip_req),
                      dma.hw_flip_base.eq(self.netdisp.flip_base)]
        # REGSEQ control plane: the receiver is also a bus master (DDC/CI via the
        # hardware I2C core, overlay/video CSRs, ...)
        self.bus.add_master(name="netdisp", master=self.netdisp.wb)
        # op 6 DAU: compact op records -> the DAU's command port; FLIP waits until the
        # DAU ops received before it have completed (dau_cmd_done)
        dau = getattr(self, "dau", None)
        if dau is not None and hasattr(dau, "cmd"):
            self.comb += [self.netdisp.dau_cmd.connect(dau.cmd),
                          self.netdisp.dau_cmd_done.eq(dau.cmd_done)]
        else:
            self.comb += self.netdisp.dau_cmd.ready.eq(1)      # no DAU: records dropped

    target.BaseSoC.__init__ = _base_init_netdisp

# 23. GMII TX timing (default ON, GMII_TX_FIX=0 disables). LiteEth's GMII PHY drives
#     GTX_CLK with DDROutput(1, 0) -- rising edge in phase with the clock edge that
#     changes TXD/TX_EN -- and TXD/TX_EN from fabric flip-flops, so the PHY (setup 2 ns,
#     hold 0 at GTX_CLK rise) samples right where the data switches; it worked only by
#     routing delay. Seen 2026-12-05 as rx_crc_errors on the RV2 (~1 per 1000 FPGA
#     frames, each a lost FLIP reply = 3 full-pixel frames in lvnd). Fix: TXD/TX_EN from
#     IOB ODDRs (SDROutput) and GTX_CLK inverted (DDROutput(0, 1)), so its rising edge
#     sits mid-bit: ~4 ns setup and ~4 ns hold, independent of placement.
if os.environ.get("GMII_TX_FIX", "1") != "0":
    import liteeth.phy.gmii as _gmii
    from litex.build.io import DDROutput as _DDROutput, SDROutput as _SDROutput
    from litex.gen import LiteXModule as _LiteXModule
    from litex.soc.interconnect import stream as _stream
    from liteeth.common import eth_phy_description as _eth_phy_description

    # gmii.py uses DDROutput only for GTX_CLK: swap the two halves = inverted clock
    _gmii.DDROutput = lambda i1, i2, o, clk=None: _DDROutput(i2, i1, o, clk)

    class _GMIITXIOB(_LiteXModule):
        def __init__(self, pads):
            self.sink = sink = _stream.Endpoint(_eth_phy_description(8))
            self.comb += sink.ready.eq(1)
            # SDROutput's default clock is ClockSignal() = eth_tx after the PHY's renamer
            if hasattr(pads, "tx_er"):
                self.specials += _SDROutput(i=0, o=pads.tx_er)
            self.specials += [
                _SDROutput(i=sink.valid, o=pads.tx_en),
                _SDROutput(i=sink.data, o=pads.tx_data),
            ]

    # GMII_TX_FIX=gtx: inverted GTX_CLK only, TXD/TX_EN stay fabric flip-flops (the full
    # fix's 10 IOB ODDRs made Router2 diverge on 2026-12-05: overuse 12k -> 26k by iter 22)
    if os.environ.get("GMII_TX_FIX") != "gtx":
        _gmii.LiteEthPHYGMIITX = _GMIITXIOB

if __name__ == "__main__":
    target.main()
