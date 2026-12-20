#!/usr/bin/env python3
"""Show what the DAU is doing (debug CSRs, bitstreams from dispc_dauq3 on) and, given an
lvnd -R record log, which logged op 6 records match the active op.

    dau_dbg.py <csr.csv> [records.bin]
"""
import struct
import sys
from litex.tools.remote.comm_udp import CommUDP

csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
eb = CommUDP("192.168.0.51", 1234, timeout=2); eb.open()
r = {k: eb.read(csr[k]) for k in csr if k.startswith(("dau_", "netdisp_dau"))}
st = r["dau_dbg_state"]
names = ["kind0", "kind1", "kind2", "tag", "RUN", "in_act", "s1_v", "s2_v", "s3_v", "out_valid",
         "wru.idle", "wru.sink.ready", "use_a", "use_b", "rda.src.valid", "rdb.src.valid",
         "rda.dma.sink.valid", "rda.dma.sink.ready", "rdb.dma.sink.valid", "rdb.dma.sink.ready",
         "rda.dma.src.valid", "rdb.dma.src.valid", "wr.cmd.valid", "wr.cmd.ready",
         "wr.wdata.valid", "wr.wdata.ready"]
size, dst, src, col, left = (r[k] for k in ["dau_dbg_size", "dau_dbg_dst", "dau_dbg_src", "dau_dbg_color", "dau_dbg_left"])
print(f"status {r['dau_status']:#x}  ops {r['dau_ops']}  netdisp cmds {r['netdisp_dau_cmds']} done {r['netdisp_dau_done']} "
      f"fifo level {r.get('netdisp_dau_level', '?')}")
print(f"active: kind {st & 7} tag {st >> 3 & 1} opa~{(st >> 26) << 2}  {size & 0xffff}x{size >> 16}  "
      f"dst {dst:#010x} src {src:#010x} color {col:#08x}")
print(f"join: rows left {left >> 16}, pixels left in row {left & 0xffff}")
if "dau_dbg_px" in r:
    px = r["dau_dbg_px"]
    print(f"pixels this op: into pipeline {px & 0xffff}, accepted by writer {px >> 16} (mod 65536)")
print("set:", " ".join(n for i, n in enumerate(names) if i > 3 and st >> i & 1))
print("clear:", " ".join(n for i, n in enumerate(names) if i > 3 and not st >> i & 1))

if len(sys.argv) > 2:
    FB = (0x40c00000, 0x40f00000, 0x41800000, 0x42000000)
    data = open(sys.argv[2], "rb").read()
    hits = []
    for i in range(0, len(data) - 23, 24):
        fid, w0, w1, w2, w3, c = struct.unpack("<6I", data[i:i + 24])
        d = FB[w0 >> 8 & 3] + (w1 >> 16) * 4096 + (w1 & 0xffff) * 4
        if d == dst and w2 == size:
            hits.append((i // 24, fid, w0, w1, w2, w3, c))
    print(f"{len(data) // 24} records logged; {len(hits)} match dst+size:")
    for h in hits[-5:]:
        print(f"  #{h[0]} frame {h[1]} w0 {h[2]:#x} xy {h[3] & 0xffff},{h[3] >> 16} wh {h[4] & 0xffff}x{h[4] >> 16} "
              f"src xy {h[5] & 0xffff},{h[5] >> 16} color {h[6]:#x}")
