#!/bin/bash
# Run a command in the openXC7 container with litex-setup on PYTHONPATH.
#   IMG=openxc7-scala  adds JDK 21 + sbt (VexiiRiscv netlist generation).
#   EB_DEPTH           Etherbone buffer depth (64 = LUT RAM, known good).
# litex-setup is mounted read-only; directories LiteX writes into are overlaid
# with private copies so the repo is never modified:
#   vexsmp-verilog/  pythondata-cpu-vexriscv-smp verilog (`define SYNTHESIS)
#   vexii-verilog/   pythondata-cpu-vexiiriscv verilog + VexiiRiscv sources
# The repo's software/ (LVGL etc.) is mounted read-only at its host path.
# BUILD_CPUS (default 4-11): CPUs the container may use. On ember's perf profile the
# turbo bins are 58x for 1-2 active cores, 56x for 3-4, 44x for 5+, E-cores 34x, so
# 4 P-cores (cpu4-11, 8 threads) beat spreading over all 20 threads. Applied with
# taskset on the container shell (rootless podman has no cpuset controller, and
# conmon/systemd do not pass the host-side affinity through).
# brams_xc4v.txt replaces yosys' BRAM library (RAMB36 SDP-72 workaround).
B=$HOME/opt/openxc7-build
LS=/workspace/vscode-linux/fpga-mcu/litex-setup
PP=$(ls -d $LS/*/ | sed 's#/$##' | tr '\n' ':')
exec podman run --rm \
  -v $LS:$LS:ro,z \
  -v $B/vexsmp-verilog:$LS/pythondata-cpu-vexriscv-smp/pythondata_cpu_vexriscv_smp/verilog:z \
  -v $B/vexii-verilog:$LS/pythondata-cpu-vexiiriscv/pythondata_cpu_vexiiriscv/verilog:z \
  -v $B/chipdb:/chipdb:z \
  -v $B/brams_xc4v.txt:/opt/openxc7/share/yosys/xilinx/brams_xc4v.txt:ro,z \
  -v $B/scala-cache/sbt:/root/.sbt:z -v $B/scala-cache/ivy2:/root/.ivy2:z \
  -v $B/scala-cache/cache:/root/.cache:z \
  -v $B/builds:/work:z \
  -v /workspace/vscode-linux/fpga-mcu/software:/workspace/vscode-linux/fpga-mcu/software:ro,z \
  -v /workspace/vscode-linux/fpga-mcu/gateware:/workspace/vscode-linux/fpga-mcu/gateware:ro,z \
  -e PYTHONPATH="$PP" -e EB_DEPTH="${EB_DEPTH:-64}" -e SEED="${SEED:-}" -e SDCARD_CLK="${SDCARD_CLK:-}" \
  -e ETHMAC="${ETHMAC:-}" -e FP_KEEP_CPU="${FP_KEEP_CPU:-}" -e EB_DDR_BRIDGE="${EB_DDR_BRIDGE:-}" -e SDR_MAIN="${SDR_MAIN:-}" -e SDR_PHASE="${SDR_PHASE:-}" -e SDR_MODULE="${SDR_MODULE:-}" -e SDR_CL="${SDR_CL:-}" -e UART_J12="${UART_J12:-}" -e JTAG_UART="${JTAG_UART:-}" -e VIDEO_TIMING="${VIDEO_TIMING:-}" -e HDMI_DDC="${HDMI_DDC:-}" -e VIDEO_FB_PATCH="${VIDEO_FB_PATCH:-}" -e VIDEO_FB_FIFO="${VIDEO_FB_FIFO:-}" -e DAU="${DAU:-}" -e VIDEO_OVERLAY="${VIDEO_OVERLAY:-}" -e NETDISP="${NETDISP:-}" -e NETDISP_PORT="${NETDISP_PORT:-}" -e NETDISP_DEPTH="${NETDISP_DEPTH:-}" -e NETDISP_RAW="${NETDISP_RAW:-}" -e ETH_MAC="${ETH_MAC:-}" -e DDC_HW="${DDC_HW:-}" -e SBC_SPI="${SBC_SPI:-}" -e GMII_TX_FIX="${GMII_TX_FIX:-}" \
  "${IMG:-openxc7}" \
  bash -lc "taskset -cp ${BUILD_CPUS:-4-11} \$\$ >/dev/null; source /opt/openxc7/export.sh; $*"
