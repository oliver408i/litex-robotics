#!/usr/bin/env python3
"""Draw the radar_lcd SoC (targets/colorlight_i9/radar_lcd.py) as a block diagram,
in the same line-drawing style as tools/draw_radar_frontend.py.

    pip install schemdraw
    python tools/draw_radar_soc.py               # -> docs/radar_soc.svg
"""
import os
import schemdraw
import schemdraw.elements as elm
import schemdraw.flow as flow

schemdraw.use("svg")
OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "radar_soc.svg")

FS = 12      # block text
WS = 10      # wire labels


def box(d, x0, y0, x1, y1, text, ls="-"):
    """Box by corners; returns (x0, y0, x1, y1) for wiring."""
    d += flow.Box(w=x1 - x0, h=y1 - y0).anchor("center").at(((x0 + x1) / 2, (y0 + y1) / 2)) \
        .label(text, fontsize=FS).linestyle(ls)
    return x0, y0, x1, y1


def wire(d, a, b, label=None, arrow=None, loc="top", ofst=None):
    e = elm.Line().at(a).to(b)
    if arrow == "->":
        e = elm.Arrow().at(a).to(b)
    elif arrow == "<->":
        e = elm.Arrow(double=True).at(a).to(b)
    if label:
        e = e.label(label, loc=loc, fontsize=WS, ofst=ofst)
    d += e


def mid(a, b):
    return (a + b) / 2


with schemdraw.Drawing(file=OUT, show=False) as d:
    d.config(fontsize=FS, font="Helvetica", lw=1.6)

    # --- FPGA boundary ---
    X0, Y0, X1, Y1 = 0, 0, 30, 17.5
    for a, b in [((X0, Y0), (X1, Y0)), ((X1, Y0), (X1, Y1)),
                 ((X1, Y1), (X0, Y1)), ((X0, Y1), (X0, Y0))]:
        d += elm.Line().at(a).to(b).linestyle("--").color("#555")
    d += elm.Label().at((X0 + 0.3, Y1 - 0.5)).label(
        "Colorlight i9  ·  ECP5 LFE5U-45F", halign="left", fontsize=13)

    # --- top row ---
    crg = box(d, 1, 12, 6.5, 15.5, "CRG\n2 × ECP5 PLL\nsys 90.625 MHz\nsys2x 181.25 · spi 183 MHz")
    cpu = box(d, 8, 12, 14, 15.5, "CPU\nVexiiRiscv superscalar\nFFT + drawing")
    eb  = box(d, 16, 12, 20.5, 15.5, "Etherbone\n(Wishbone master)")
    eth = box(d, 23, 12, 29, 15.5, "LiteEth\nMAC / IP / UDP")

    # --- bus ---
    BUS = 10
    d += elm.Line().at((1, BUS)).to((23, BUS)).linewidth(4)
    d += elm.Label().at((1, BUS + 0.45)).label(
        "Wishbone / CSR bus  (sys 90.625 MHz)", halign="left", fontsize=WS)

    wire(d, (mid(cpu[0], cpu[2]), cpu[1]), (mid(cpu[0], cpu[2]), BUS), arrow="<->")
    wire(d, (mid(eb[0], eb[2]), eb[1]), (mid(eb[0], eb[2]), BUS), arrow="<->")
    wire(d, (eb[2], 13.75), (eth[0], 13.75), "UDP :1234", arrow="<->")

    # --- bottom row (on the bus) ---
    R0, R1 = 5, 8
    dram  = box(d, 1, R0, 5, R1, "LiteDRAM\nhalf-rate PHY")
    flash = box(d, 5.7, R0, 9.7, R1, "SPI flash\nctrl")
    uart  = box(d, 10.4, R0, 13.2, R1, "UART")
    lcd   = box(d, 13.9, R0, 18.4, R1, "LCD engine\nDMA + SPI")
    acpu  = box(d, 19.1, R0, 21.9, R1, "adc_cpu\nlast / count\nCSRs")
    for b in (dram, flash, uart, acpu):
        x = mid(b[0], b[2])
        wire(d, (x, R1), (x, BUS), arrow="<->")
    wire(d, (mid(lcd[0], lcd[2]), R1), (mid(lcd[0], lcd[2]), BUS), arrow="<->",
         label="DMA master", loc="bottom", ofst=(0.2, 0))

    # --- ADC column ---
    strm = box(d, 23, 8.5, 29, 11, "ADCStreamer\nFIFO + packetizer")
    samp = box(d, 23, 3, 29, 6.5, "MCP3008Sampler\nhardware-timed\n20 ksps")
    wire(d, (strm[0], BUS), (23, BUS))
    wire(d, (26, samp[3]), (26, strm[1]), "samples", arrow="->", loc="bottom")
    wire(d, (26, strm[3]), (26, eth[1]), "UDP :5005", arrow="->", loc="bottom")
    wire(d, (samp[0], 5.75), (acpu[2], 5.75), arrow="->")
    d += elm.Label().at((22.45, 6.1)).label("tap", fontsize=WS, halign="center", valign="bottom")

    # --- off-chip parts ---
    E0, E1 = -5, -2
    xdram  = box(d, 0, E0, 5, E1, "SDRAM\nM12L64322A\n8 MB, 32-bit")
    xflash = box(d, 5.7, E0, 9.7, E1, "W25Q64\n8 MB flash")
    xprobe = box(d, 10.4, E0, 13.2, E1, "MCU probe\nconsole")
    xlcd   = box(d, 13.9, E0, 19.6, E1, "ST7796S LCD\n320 × 480\n+ FT6336U touch")
    xadc   = box(d, 23, E0, 29, E1, "MCP3008\n10-bit ADC")
    wire(d, (3, R0), (3, E1), "181.25 MHz", arrow="<->", loc="bottom")
    wire(d, (7.7, R0), (7.7, E1), "SPI", arrow="<->", loc="bottom")
    wire(d, (11.8, R0), (11.8, E1), "115200", arrow="<->", loc="bottom")
    wire(d, (15.4, R0), (15.4, E1), "SPI 91.7 MHz", arrow="->", loc="bottom")
    wire(d, (17.6, R0), (17.6, E1), "I²C", arrow="<->", loc="bottom")
    wire(d, (26, samp[1]), (26, E1), "SPI 1 MHz", arrow="<->", loc="bottom")

    xphy = box(d, 32, 12, 36, 15.5, "GbE PHY\n(RGMII)")
    wire(d, (eth[2], 13.75), (xphy[0], 13.75), arrow="<->")
    d += elm.Arrow().at((34, 12)).to((34, 9.5)).label("laptop\nadc_scope.py", loc="bottom", fontsize=WS)

    d += elm.Label().at((-1.8, 13.75)).label("25 MHz", fontsize=WS)
    d += elm.Arrow().at((-1.0, 13.75)).to((crg[0], 13.75))
    d += elm.Arrow().at((26, E0 - 1.5)).to((26, E0)).label(
        "analog front end (CDM324 IF)", loc="bottom", fontsize=WS)
