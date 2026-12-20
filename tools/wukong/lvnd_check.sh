#!/bin/bash
# Compare what the FPGA shows with what LVGL rendered on the RV2: pause lvnd, dump its
# frame, capture the scanned-out buffer, diff (per-channel tolerance for DAU vs LVGL
# blend rounding), resume.   tools/lvnd_check.sh <csr.csv> [tolerance]
CSV=$(readlink -f "$1"); TOL=${2:-3}
P=/workspace/vscode-linux/fpga-mcu/.venv/bin/python
ssh root@192.168.0.224 'pkill -USR1 -x lvnd; sleep 0.3; pkill -USR2 -x lvnd; sleep 0.3'
scp -q root@192.168.0.224:/tmp/lvnd_fb.raw /tmp/claude-1000/lvnd_fb.raw 2>/dev/null || { mkdir -p /tmp/claude-1000; scp -q root@192.168.0.224:/tmp/lvnd_fb.raw /tmp/claude-1000/lvnd_fb.raw; }
$P - "$CSV" "$TOL" <<'PY'
import sys, struct
from litex.tools.remote.comm_udp import CommUDP
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
tol = int(sys.argv[2])
c = CommUDP("192.168.0.51", 1234, timeout=2); c.open()
base = c.read(csr["video_framebuffer_dma_base_active"])
W, H = 1024, 600
words = []
for i in range(0, W * H, 255):
    words += c.read(base + 4 * i, min(255, W * H - i), burst="incr")
loc = struct.unpack(f"<{W*H}I", open("/tmp/claude-1000/lvnd_fb.raw", "rb").read())
bad = exact = 0; worst = 0; first = None
for i in range(W * H):
    a, b = words[i], loc[i]
    if (a ^ b) & 0xffffff == 0:
        exact += 1; continue
    d = max(abs((a >> s & 255) - (b >> s & 255)) for s in (0, 8, 16))
    worst = max(worst, d)
    if d > tol:
        bad += 1
        first = first or (i % W, i // W, a & 0xffffff, b & 0xffffff)
print(f"shown buffer 0x{base:08x} vs RV2 frame: {exact} exact, {W*H-exact-bad} within +-{tol}, "
      f"{bad} worse (max channel diff {worst}){'' if not first else f', first {first}'}")
PY
ssh root@192.168.0.224 'pkill -USR1 -x lvnd'
