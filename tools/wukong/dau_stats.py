#!/usr/bin/env python3
# Print lvgltest's DAU profiling block (firmware built with make DAU=1 DAU_STATS=1).
import struct
from litex.tools.remote.comm_udp import CommUDP
BASE = 0x40bfe100
c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
w = c.read(BASE, 32, burst="incr"); c.close()
if w[0] != 0x31545344:
    raise SystemExit(f"no stats block (magic {w[0]:08x})")
ops, px = w[1:9], w[9:17]
clean, setup, wait, inval = w[17:21]
hist, sw_other = w[21:27], w[27]
names = ["-", "FILL", "FILL_OPA", "FILL_MASK", "COPY", "BLEND_ARGB", "BLEND_OPA", "-"]
n = sum(ops)
for k in range(1, 7):
    if ops[k]:
        print(f"{names[k]:11s} {ops[k]:8d} ops {px[k]:11d} px  avg {px[k]//ops[k]:6d} px/op")
tot = clean + setup + wait + inval
print(f"total {n} ops, {sum(px)} px; CPU cycles per op: clean {clean//max(n,1)}, setup {setup//max(n,1)}, "
      f"wait {wait//max(n,1)}, inval {inval//max(n,1)} (sum {tot//max(n,1)})")
print(f"wait = {100*wait//max(tot,1)}% of DAU-path cycles; total DAU path {tot/100e6:.1f} s at 100 MHz")
print("area histogram  <64(sw) <256 <1k <4k <16k more:", hist, " other sw fallbacks:", sw_other)
