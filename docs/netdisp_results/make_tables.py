#!/usr/bin/env python3
"""Per-scene tables (FPS / render / flush / CPU) from lvnd benchmark logs in raw/.
Add a run: copy its log into raw/, append (label, log name without .log) to `runs`, then
    cd docs/netdisp_results/raw && python3 ../make_tables.py
and paste the output into ../../netdisp_results.md.
    python3 ../make_tables.py R23 R24 R25 ...   -> only those runs as columns"""
import re, sys
runs = [("R1", "bench"), ("R2", "bench2"), ("R3", "soak1"), ("R4", "soak2"), ("R5", "soak3"),
        ("R6", "bm_pix3"), ("R7", "bm_pix"), ("R8", "bm_fills"), ("R9", "bm2_pix"), ("R10", "bm2_fills"),
        ("R11", "bm3_pix"), ("R12", "bm3_fills"), ("R13", "bm4_fills"), ("R14", "bm7_pix"),
        ("R15", "bm7_fills"), ("R16", "chk"), ("R17", "bm8_pixc"), ("R18", "bm8_pixcE"),
        ("R19", "bm8_fillsc"), ("R20", "bm8_fillscE"),
        ("R21", "bm10_pix_udp"), ("R22", "bm10_pix_raw"), ("R23", "bm10_fills_udp"), ("R24", "bm10_fills_raw"),
        ("R25", "bm11_fills_udp"), ("R26", "bm11_text_udp"), ("R27", "bm11_fills_raw"), ("R28", "bm11_text_raw"),
        ("R29", "bm12_fills_udp"), ("R30", "bm12_text_udp"), ("R31", "bm12_fills_raw"), ("R32", "bm12_text_raw"),
        ("R33", "bm13_text_udp"), ("R34", "bm13_text_raw"),
        ("R35", "bm14_fills_udp"), ("R36", "bm14_text_udp"), ("R37", "bm14_fills_raw"), ("R38", "bm14_text_raw"),
        ("R39", "bm14_text_raw2"), ("R40", "bm14_text_raw_G0_calibration")]
def summ(f):
    t = open(f + ".log").read().split("Benchmark Summary")[1].splitlines()
    out = {}
    for l in t:
        p = [x.strip() for x in l.split(",")]
        if len(p) == 6 and p[2].isdigit():
            out[p[0]] = (p[1], int(p[2]), int(p[3]), int(p[4]), int(p[5]))
    return out
if len(sys.argv) > 1:
    runs = [(r, f) for r, f in runs if r in sys.argv[1:]]
S = {r: summ(f) for r, f in runs}
scenes = list(S[runs[0][0]].keys())
def table(cols, idx, title):
    print(f"\n{title}\n")
    print("| Scene | " + " | ".join(cols) + " |")
    print("|---" * (len(cols) + 1) + "|")
    for sc in scenes:
        print(f"| {sc.replace('All scenes avg.', '**All scenes avg.**')} | " + " | ".join(str(S[c].get(sc, ('-',)*5)[idx]) for c in cols) + " |")
table([r for r, _ in runs], 1, "FPS")
table([r for r, _ in runs], 3, "render ms")
table([r for r, _ in runs], 4, "flush ms")
table([r for r, _ in runs], 0, "CPU (LVGL's estimate)")
print()
for r, f in runs:
    lines = [l.strip() for l in open(f + ".log") if l.startswith("lvnd")]
    last = [l for l in lines if "frames/s" in l][-1]
    text = [l for l in lines if "glyph ops" in l]
    print(f"- {r} ({f}.log) final stats line: `{last}`" + (f" / `{text[-1]}`" if text else ""))
