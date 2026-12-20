#!/bin/bash
# Halt the CPU (left halted) and stop all video output so the monitor goes to standby.
#   tools/screen_off.sh [csr.csv]     (default: builds/vexii_fb600g_s5/csr.csv)
# Turns off the overlay, the framebuffer DMA and the video timing generator (no sync
# at all -> "no signal"). Undo: reload firmware / reprogram, or write the enables back.
cd ~/opt/openxc7-build
CSV=$(readlink -f "${1:-builds/vexii_fb600g_s5/csr.csv}")
/usr/bin/openocd -f openocd_xc7_ch347.cfg -c 'target create riscv.cpu.0 riscv -chain-position xc7.tap' \
    -c 'riscv use_bscan_tunnel 6 1' -c init -c halt -c shutdown 2>&1 | grep -E 'halted|Error' | head -2
/workspace/vscode-linux/fpga-mcu/.venv/bin/python - "$CSV" <<'PY'
import sys
from litex.tools.remote.comm_udp import CommUDP
csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
c = CommUDP("192.168.0.51", 1234, timeout=1); c.open()
for n in ("video_overlay_enable", "video_framebuffer_dma_enable", "video_framebuffer_vtg_enable"):
    if n in csr:
        c.write(csr[n], 0)
print("video off:", {n: c.read(csr[n]) for n in ("video_framebuffer_dma_enable", "video_framebuffer_vtg_enable") if n in csr})
PY
