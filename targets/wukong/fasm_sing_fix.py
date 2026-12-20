#!/usr/bin/env python3
# openXC7 FASM fix for single-site I/O tiles ([LR]IOI3_SING) at the top of a bank.
#
# nextpnr writes those tiles' site features at index 1 (OLOGIC_Y1/ILOGIC_Y1) and
# remaps the OLOGIC clock pip to index 1, but leaves the ILOGIC clock pips at
# index 0 (IOI_ILOGIC0_CLK/CLKB). Those pips carry real config bits, so the
# site's input register never gets a clock and reads its reset value forever.
# Found 2026-11-10 on the Wukong SD CMD pin (J8, RIOI3_SING_X57Y149): every SD
# response read all-zero; with this rewrite the card answers.
#
# Rewrites every *.fasm in the current directory in place. Idempotent.
import glob, re

SING = re.compile(r"^([LR]IOI3_SING_X\d+Y\d+)\.")
for path in glob.glob("*.fasm"):
    lines = open(path).read().splitlines()
    y1 = {m.group(1) for l in lines if (m := SING.match(l))
          and re.match(r"^[^.]+\.(ILOGIC|OLOGIC)_Y1\.", l)}
    n = 0
    for i, l in enumerate(lines):
        m = SING.match(l)
        if m and m.group(1) in y1 and re.match(r"^[^.]+\.IOI_ILOGIC0_CLKB?\.", l):
            lines[i] = l.replace(".IOI_ILOGIC0_CLK", ".IOI_ILOGIC1_CLK", 1)
            n += 1
    if n:
        open(path, "w").write("\n".join(lines) + "\n")
    print(f"fasm_sing_fix: {path}: {n} ILOGIC clock pip(s) remapped on {len(y1)} top-of-bank SING tile(s)")
