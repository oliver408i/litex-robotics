#!/usr/bin/env python3
"""Render a tools/floorplan_dump.py dump as an SVG floorplan, one colour per SoC block.

    python3 tools/draw_floorplan.py <dump dir> <out.svg> [<build>/gateware/<top>.v]

The optional Verilog lets LiteX's anonymous FIFO memories (storage_N) be named
after the FIFO that owns them.

Wukong (XC7A100T, openXC7) copy of tools/draw_floorplan.py: classes/parts for the
VexiiRiscv Linux SoC; feed it a dump converted by fp_xc7_to_ecp5names.py.
"""
import os
import collections, json, re, sys

DIR, OUT = sys.argv[1], sys.argv[2]
VERILOG = sys.argv[3] if len(sys.argv) > 3 else None
DUMP = os.path.join(DIR, "placement.jsonl")
sites = json.load(open(os.path.join(DIR, "sites.json")))

# (label, colour, regex over cell name / net names / src). First match wins.
CLASSES = [
    ("CPU (VexiiRiscv)",  "#4e79a7", r"VexiiRiscv"),
    ("Etherbone",         "#8cd17d", r"etherbone"),
    ("Ethernet MAC/IP",   "#59a14f", r"ethcore|ethmac|eth1_|eth_clocks|main_rx_|main_tx_|liteethphy|ethphy|main_mdc|mdio"),
    ("SD card",           "#e15759", r"sdcard|sdphy|sdcore|block2mem|mem2block|sdpads"),
    ("DDR3 PHY",          "#ffbe7d", r"a7ddrphy"),
    ("SDRAM controller",  "#f28e2b", r"sdram|litedram|dfi|bankmachine|refresher|full_rate|multiplexer"),
    ("ROM / SRAM",        "#76b7b2", r"(^|\s)(rom|sram)\.|data_mem_grain|tag_mem"),
    ("Bus / CSR / misc",  "#9c755f", r"csr_bankarray|wishbone|socbushandler|interface\d|wukong|crg|serial|uart|timer|ctrl_|dma_bus|axi"),
]
UNKNOWN = ("unattributed", "#cfcfcf")

# Callouts for the notable parts inside each block: (text, regex over cell name / output nets).
# Placed where the logic cells that match by name are densest.
PARTS = [
    ("fetch + I$",         r"FetchL1Plugin|logic_core\.fetch|AlignerPlugin|vexiis_0_iBus"),
    ("load/store + D$",    r"LsuL1Plugin|LsuPlugin|lsuL1Bus|vexiis_0_dBus"),
    ("register file",      r"integer_RegFilePlugin"),
    ("execute lanes",      r"logic_core\.(execute|early0|early1|late0|late1)"),
    ("multiplier",         r"MulPlugin"),
    ("branch predictor",   r"BtbPlugin|GSharePlugin|LearnPlugin|HistoryPlugin"),
    ("decode / dispatch",  r"DecoderPlugin|DispatchPlugin|logic_core\.decode"),
    ("CSR / trap",         r"CsrAccessPlugin|CsrRamPlugin|TrapPlugin|PerformanceCounterPlugin"),
    ("CPU bus bridges",    r"peripheral_bus|peripheral_toAxi|mBus|mem_toAxi4|splited_mBus|pBus_"),
    ("ARP",                r"ethcore_arp"),
    ("IP / UDP",           r"ethcore_ip|ethcore_crossbar|ethcore_udp"),
    ("ICMP (ping)",        r"ethcore_icmp"),
    ("Ethernet MAC",       r"ethcore_mac"),
    ("Etherbone",          r"etherbone"),
    ("UDP packetizer",     r"main_stream_(tx|hdr)"),
    ("MCP3008 sampler",    r"main_stream_(cnt|period|bitcnt|divcnt|rx|widx|internal)|mcp3008"),
    ("LCD DMA + queue",    r"main_lcd_(a|q|addr|cached|cur|word|coord|frame|fill|step|gap)"),
    ("LCD SPI shifter",    r"SPI_host|main_lcd_(tx|asyncfifo|graycounter)"),
    ("touch I²C",          r"ctp_|i2cmaster"),
    ("SDRAM bank machines", r"bankmachine|refresher|multiplexer"),
    ("DDR3 PHY",           r"a7ddrphy"),
    ("SD card",            r"sdphy|sdcore|block2mem|mem2block"),
    ("CSR banks",          r"csr_bankarray"),
    ("SPI flash",          r"spiflash|litespi"),
]

cells = [json.loads(l) for l in open(DUMP)]

def classify(c):
    hay = " ".join([c["n"], *c["o"], c["a"].get("src", "").split("|")[0].rsplit("/", 1)[-1]])
    for i, (_, _, rx) in enumerate(CLASSES):
        if re.search(rx, hay):
            return i
    return None

cls = [classify(c) for c in cells]

# Propagate labels to anonymous ($abc...) logic through shared nets, skipping clocks/high fanout.
net_cells = collections.defaultdict(list)
for k, c in enumerate(cells):
    for n in c["o"] + c["i"]:
        net_cells[n].append(k)
nets = {n: ks for n, ks in net_cells.items() if len(ks) <= 32 and "glbnet" not in n}
cell_nets = [[n for n in c["o"] + c["i"] if n in nets] for c in cells]
for _ in range(20):
    changed = 0
    new = list(cls)
    for k, v in enumerate(cls):
        if v is not None:
            continue
        votes = collections.Counter(cls[j] for n in cell_nets[k] for j in nets[n] if cls[j] is not None)
        if votes:
            new[k] = votes.most_common(1)[0][0]
            changed += 1
    cls = new
    if not changed:
        break

# Short tags printed inside each block RAM.
fifo_owner = {}
if VERILOG:
    for m in re.finditer(r"(storage_\d+)\[(\w+?)_wrport_adr\] <=", open(VERILOG).read()):
        fifo_owner[m.group(1)] = m.group(2)

def bram_tag(name):
    for rx, tag in [(r"FetchL1Plugin", "I$"), (r"LsuL1Plugin", "D$"), (r"BtbPlugin", "BTB"),
                    (r"GSharePlugin", "GSH"), (r"^rom\.", "ROM"), (r"^sram\.", "SRAM"),
                    (r"data_mem_grain", "L2"), (r"tag_mem", "L2T")]:
        if re.search(rx, name):
            return tag
    m = re.match(r"(storage_\d+)", name)
    if m:
        owner = fifo_owner.get(m.group(1), "")
        for rx, tag in [(r"etherbone", "EB"), (r"icmp", "ICMP"), (r"main_stream", "ADC"), (r"lcd", "LCD")]:
            if re.search(rx, owner):
                return tag
        return "FIFO"
    return ""

# Per-tile majority (logic) + special sites.
tiles = collections.defaultdict(collections.Counter)
special = []
for c, k in zip(cells, cls):
    if c["t"] in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_RAMW"):
        tiles[(c["x"], c["y"])][k] += 1
    elif c["t"] in ("DP16KD", "MULT18X18D", "EHXPLLL", "TRELLIS_IO"):
        special.append((c, k))

X = max(max(c["x"] for c in cells), max(s[1] for s in sites)) + 1
Y = max(max(c["y"] for c in cells), max(s[2] for s in sites)) + 1
S = 12                     # marker size (block RAM / DSP / PLL / pins)
# Separate tile pitches: Artix-7 CLB tiles are wide and short, so square tiles
# draw the compacted grid ~4x too tall. FP_SX/FP_SY override.
SX = float(os.environ.get("FP_SX", 20))
SY = float(os.environ.get("FP_SY", 6))
ML, MT = 20, 60
W, H = ML * 2 + X * SX + 260, MT + Y * SY + 40

colour = lambda k: CLASSES[k][1] if k is not None else UNKNOWN[1]
svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
       f'font-family="Helvetica, Arial, sans-serif">',
       f'<rect width="{W}" height="{H}" fill="#fff"/>',
       f'<text x="{ML}" y="32" font-size="20" font-weight="700">Wukong VexiiRiscv Linux SoC — openXC7 placement on XC7A100T</text>',
       f'<text x="{ML}" y="50" font-size="12" fill="#555">each square = one CLB tile (nextpnr-xilinx grid), coloured by the block with most cells in it; '
       f'paler = partly filled</text>',
       f'<rect x="{ML}" y="{MT}" width="{X*SX}" height="{Y*SY}" fill="#fafafa" stroke="#888"/>']
used_special = {(c["t"], c["x"], c["y"]) for c, _ in special}
for t, x, y in sites:
    if t == "TRELLIS_COMB" and (x, y) not in tiles:
        svg.append(f'<rect x="{ML+x*SX+0.5}" y="{MT+y*SY+0.5}" width="{SX-1}" height="{SY-1}" fill="#fff" stroke="#ddd" stroke-width="0.6"/>')
    elif t == "DP16KD" and (t, x, y) not in used_special:
        cx, cy = ML + x * SX + SX / 2, MT + y * SY + SY / 2
        svg.append(f'<rect x="{cx-S*0.9}" y="{cy-S*0.45}" width="{S*1.8}" height="{S*0.9}" fill="#fff" stroke="#999"/>')
    elif t == "MULT18X18D" and (t, x, y) not in used_special:
        cx, cy = ML + x * SX + SX / 2, MT + y * SY + SY / 2
        svg.append(f'<rect x="{cx-S*0.6}" y="{cy-S*0.6}" width="{S*1.2}" height="{S*1.2}" fill="#fff" stroke="#999" stroke-dasharray="2 1"/>')
for (x, y), cnt in tiles.items():
    k, n = cnt.most_common(1)[0]
    total = sum(cnt.values())
    op = 0.35 + 0.65 * min(1.0, total / 16)
    svg.append(f'<rect x="{ML+x*SX+0.5}" y="{MT+y*SY+0.5}" width="{SX-1}" height="{SY-1}" '
               f'fill="{colour(k)}" fill-opacity="{op:.2f}"/>')
for c, k in special:
    cx, cy = ML + c["x"] * SX + SX / 2, MT + c["y"] * SY + SY / 2
    if c["t"] == "DP16KD":
        svg.append(f'<rect x="{cx-S*0.9}" y="{cy-S*0.45}" width="{S*1.8}" height="{S*0.9}" fill="{colour(k)}" stroke="#000" stroke-width="1.2"/>'
                   f'<text x="{cx}" y="{cy+2.6}" font-size="7.5" font-weight="700" fill="#fff" text-anchor="middle">{bram_tag(c["n"])}</text>')
    elif c["t"] == "MULT18X18D":
        svg.append(f'<rect x="{cx-S*0.6}" y="{cy-S*0.6}" width="{S*1.2}" height="{S*1.2}" fill="{colour(k)}" stroke="#000" stroke-width="1.2" stroke-dasharray="2 1"/>'
                   f'<text x="{cx}" y="{cy+2.4}" font-size="6.5" font-weight="700" fill="#fff" text-anchor="middle">×</text>')
    elif c["t"] == "EHXPLLL":
        svg.append(f'<circle cx="{cx}" cy="{cy}" r="{S*0.8}" fill="#fff" stroke="#000" stroke-width="1.5"/>'
                   f'<text x="{cx}" y="{cy+3}" font-size="8" text-anchor="middle">PLL</text>')
    else:  # IO
        svg.append(f'<circle cx="{cx}" cy="{cy}" r="{S*0.3}" fill="{colour(k)}" stroke="#000" stroke-width="0.8"/>')

# Part callouts: at the densest cluster of the name-matched logic cells, nudged apart if they collide.
logic = [c for c in cells if c["t"] in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_RAMW")]
anchors = []
for text, rx in PARTS:
    pts = [(c["x"], c["y"]) for c in logic if re.search(rx, " ".join([c["n"], *c["o"]]))]
    if len(pts) < 15:
        continue
    grid = collections.Counter(pts)
    R = 3
    tx, ty = max(grid, key=lambda t: sum(grid.get((t[0] + i, t[1] + j), 0)
                                          for i in range(-R, R + 1) for j in range(-R, R + 1)))
    anchors.append((text, ML + tx * SX + SX / 2, MT + ty * SY + SY / 2))

def clear(bx, by, w, h, boxes, dots):
    return (all(bx + w < qx or qx + qw < bx or by + h < qy or qy + qh < by for qx, qy, qw, qh in boxes)
            and all(not (bx - 4 < dx < bx + w + 4 and by - 4 < dy < by + h + 4) for dx, dy in dots))

# Labels must not hide the block RAM tags either.
boxes = [(ML + c["x"] * SX + SX / 2 - S * 0.9, MT + c["y"] * SY + SY / 2 - S * 0.45, S * 1.8, S * 0.9)
         for c, _ in special if c["t"] == "DP16KD"]
leaders, labels = [], []
for k, (text, cx, cy) in enumerate(anchors):
    w, h = 6.4 * len(text) + 12, 17
    others = [(ax, ay) for j, (_, ax, ay) in enumerate(anchors) if j != k]
    for dy in [0, 18, -18, 36, -36, 54, -54, 72, -72, 90, -90]:
        bx = min(max(cx - w / 2, ML + 2), ML + X * SX - w - 2)
        by = cy - h / 2 + dy
        if clear(bx, by, w, h, boxes, others):
            break
    boxes.append((bx, by, w, h))
    if dy:
        leaders.append(f'<line x1="{cx}" y1="{cy}" x2="{cx}" y2="{by + (h if dy < 0 else 0)}" stroke="#222" stroke-width="1.2"/>')
    leaders.append(f'<circle cx="{cx}" cy="{cy}" r="2.8" fill="#222" stroke="#fff" stroke-width="0.8"/>')
    labels.append(f'<rect x="{bx}" y="{by}" width="{w}" height="{h}" rx="4" fill="#fff" fill-opacity="0.92" stroke="#222" stroke-width="1"/>'
                  f'<text x="{bx + w / 2}" y="{by + 12.5}" font-size="11.5" font-weight="700" fill="#111" text-anchor="middle">{text}</text>')
svg += leaders + labels

# Legend with cell counts (LUT/FF/RAM cells).
if os.path.exists(os.path.join(DIR, "region.json")):
    rx0, ry0, rx1, ry1 = json.load(open(os.path.join(DIR, "region.json")))
    svg.append(f'<rect x="{ML+rx0*SX-1}" y="{MT+ry0*SY-1}" width="{(rx1-rx0+1)*SX+2}" height="{(ry1-ry0+1)*SY+2}" '
               f'fill="none" stroke="#d62728" stroke-width="3" stroke-dasharray="10 5"/>')
    svg.append(f'<text x="{ML+rx1*SX+SX-4}" y="{MT+ry1*SY+SY+16}" font-size="13" font-weight="700" fill="#d62728" text-anchor="end">CPU region (floorplan)</text>')
lx, ly = ML + X * SX + 30, MT + 10
counts = collections.Counter(k for c, k in zip(cells, cls) if c["t"] in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_RAMW"))
total = sum(counts.values())
entries = [(CLASSES[i][0], CLASSES[i][1], counts[i]) for i in range(len(CLASSES))] + [(UNKNOWN[0], UNKNOWN[1], counts[None])]
for i, (lab, col, n) in enumerate(entries):
    y = ly + i * 24
    svg.append(f'<rect x="{lx}" y="{y}" width="16" height="16" fill="{col}"/>')
    svg.append(f'<text x="{lx+24}" y="{y+13}" font-size="13">{lab}</text>')
    svg.append(f'<text x="{lx+225}" y="{y+13}" font-size="12" fill="#555" text-anchor="end">{100*n/total:.0f}%</text>')
y = ly + len(entries) * 24 + 16
legend = [
    (lambda y: f'<rect x="{lx}" y="{y+1}" width="14" height="14" fill="#fff" stroke="#ddd"/>', "unused logic tile"),
    (lambda y: f'<rect x="{lx-2}" y="{y+3}" width="20" height="10" fill="#ccc" stroke="#000"/>', "block RAM (DP16KD)"),
    (lambda y: f'<rect x="{lx+1}" y="{y+1}" width="14" height="14" fill="#ccc" stroke="#000" stroke-dasharray="2 1"/>', "DSP multiplier"),
    (lambda y: f'<circle cx="{lx+8}" cy="{y+8}" r="4" fill="#ccc" stroke="#000"/>', "I/O pin"),
    (lambda y: f'<circle cx="{lx+8}" cy="{y+8}" r="9" fill="#fff" stroke="#000"/>', "PLL"),
]
for shape, lab in legend:
    svg.append(shape(y))
    svg.append(f'<text x="{lx+24}" y="{y+13}" font-size="13">{lab}</text>')
    y += 24
svg.append(f'<text x="{lx}" y="{y+16}" font-size="12" fill="#555">outlined = unused site</text>')
y += 44
for line in ["Block RAM tags:", "I$, D$ — CPU L1 caches", "BTB, GSH — branch predictor", "L2, L2T — L2 cache data, tags",
             "ROM — BIOS", "SRAM — on-chip RAM", "EB — Etherbone FIFOs", "ICMP — ping echo buffer", "ADC — sample FIFO",
             "× — DSP multiplier (CPU MUL)"]:
    svg.append(f'<text x="{lx}" y="{y}" font-size="12" fill="#333"{" font-weight=\"700\"" if line.endswith(":") else ""}>{line}</text>')
    y += 18
svg.append("</svg>")
open(OUT, "w").write("\n".join(svg))

for lab, col, n in entries:
    print(f"{lab:22s} {n:6d}  {100*n/total:5.1f}%")
print("grid", X, Y)
