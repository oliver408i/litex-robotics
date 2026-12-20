#!/usr/bin/env python3
# Map a floorplan_dump_xc7.py dump onto the ECP5 cell/site names that the repo's
# tools/draw_floorplan.py understands, so it can render Artix-7 placements as is.
#   fp_xc7_to_ecp5names.py <xc7 dump dir> <out dir> [--compact]
# --compact drops grid columns/rows that hold no drawn site or cell (Xilinx
# interconnect, clock-spine and HCLK tiles), packing the picture without
# changing anything's neighbours.
import json, os, sys

CELL = {"SLICE_LUTX": "TRELLIS_COMB", "CARRY4": "TRELLIS_COMB", "SELMUX2_1": "TRELLIS_COMB",
        "SLICE_FFX": "TRELLIS_FF",
        "RAMB18E1_RAMB18E1": "DP16KD", "RAMB36E1_RAMB36E1": "DP16KD",
        "DSP48E1_DSP48E1": "MULT18X18D",
        "MMCME2_ADV_MMCME2_ADV": "EHXPLLL", "PLLE2_ADV_PLLE2_ADV": "EHXPLLL",
        "PAD": "TRELLIS_IO"}
SITE = {"SLICE_LUTX": "TRELLIS_COMB", "RAMB18E1_RAMB18E1": "DP16KD", "RAMB36E1_RAMB36E1": "DP16KD",
        "RAMB18E1": "DP16KD", "RAMB36E1": "DP16KD", "DSP48E1_DSP48E1": "MULT18X18D", "DSP48E1": "MULT18X18D"}
src, dst = sys.argv[1], sys.argv[2]
compact = "--compact" in sys.argv[3:]
os.makedirs(dst, exist_ok=True)
cells = []
for line in open(os.path.join(src, "placement.jsonl")):
    d = json.loads(line)
    if d["t"] in CELL:
        d["t"] = CELL[d["t"]]; cells.append(d)
sites = sorted({(SITE[t], x, y) for t, x, y in json.load(open(os.path.join(src, "sites.json"))) if t in SITE})
if compact:
    xs = sorted({x for _, x, _ in sites} | {c["x"] for c in cells})
    ys = sorted({y for _, _, y in sites} | {c["y"] for c in cells})
    mx = {x: i for i, x in enumerate(xs)}
    my = {y: i for i, y in enumerate(ys)}
    for c in cells:
        c["x"], c["y"] = mx[c["x"]], my[c["y"]]
    sites = [(t, mx[x], my[y]) for t, x, y in sites]
    print(f"compact: {len(xs)} of {max(xs)+1} columns, {len(ys)} of {max(ys)+1} rows kept")
    # FP_REGION="x0,y0,x1,y1" (raw grid, inclusive) -> region.json in packed coords
    if os.environ.get("FP_REGION"):
        rx0, ry0, rx1, ry1 = (int(v) for v in os.environ["FP_REGION"].split(","))
        inx = [mx[x] for x in xs if rx0 <= x <= rx1]; iny = [my[y] for y in ys if ry0 <= y <= ry1]
        json.dump([min(inx), min(iny), max(inx), max(iny)], open(os.path.join(dst, "region.json"), "w"))
n = len(cells)
with open(os.path.join(dst, "placement.jsonl"), "w") as f:
    for c in cells:
        f.write(json.dumps(c) + "\n")
json.dump(sites, open(os.path.join(dst, "sites.json"), "w"))
print(f"{n} cells, {len(sites)} sites -> {dst}")
