#!/usr/bin/env python3
# Drive the FIFO BISTs in builds/bram_bist over Etherbone (CommUDP, no server)
# and print a pass/fail table. Each BIST runs `count` transfers under each
# valid/ready pressure setting.
import csv, sys, time
from litex.tools.remote.comm_udp import CommUDP

CSV = sys.argv[1] if len(sys.argv) > 1 else "csr.csv"
COUNT = int(sys.argv[2], 0) if len(sys.argv) > 2 else 1 << 16

regs = {}
for row in csv.reader(open(CSV)):
    if row and row[0] == "csr_register" and row[1].startswith("bist_"):
        regs[row[1]] = int(row[2], 0)
names = sorted({r[5:].rsplit("_", 1)[0] for r in regs
                if r.endswith("_start")},
               key=lambda n: (n.split("_")[0], int(n.split("_w")[1].split("_")[0]),
                              int(n.split("_d")[1])))
names = sorted({k[len("bist_"):-len("_start")] for k in regs if k.endswith("_start")},
               key=lambda n: (n.split("_")[0], int(n.split("_w")[1].split("_")[0]),
                              int(n.split("_d")[1])))

c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
def rd(n, f): return c.read(regs[f"bist_{n}_{f}"])
def wr(n, f, v): c.write(regs[f"bist_{n}_{f}"], v)

# (vthr, rthr): 0 = always. (0,0) streaming, (0,3) fills (writer fast,
# reader slow), (3,0) drains (empty most of the time), (2,2) random both.
PRESSURES = [(0, 0), (0, 3), (3, 0), (2, 2)]
print(f"{'fifo':18s}" + "".join(f"  v{v}r{r:<6d}" for v, r in PRESSURES))
for n in names:
    cells = []
    for v, r in PRESSURES:
        wr(n, "count", COUNT); wr(n, "vthr", v); wr(n, "rthr", r); wr(n, "start", 1)
        t = time.time()
        while not rd(n, "done") and time.time() - t < 2: time.sleep(0.01)
        done, errs, recv = rd(n, "done"), rd(n, "errors"), rd(n, "received")
        if not done:
            cells.append(f"HANG@{recv}")
        elif errs:
            cells.append(f"ERR {errs}")
            if (v, r) == PRESSURES[0] or errs:
                first = (rd(n, "bad_idx"), rd(n, "bad_got"), rd(n, "bad_exp"))
                cells[-1] += f"[{first[0]}:{first[1]:08x}/{first[2]:08x}]"
        else:
            cells.append("ok")
    print(f"{n:18s}" + "".join(f"  {x:<9s}" for x in cells))
c.close()
