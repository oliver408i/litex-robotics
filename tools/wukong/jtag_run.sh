#!/bin/bash
# Load an ELF into the Wukong's VexiiRiscv over the FPGA's own JTAG (CH347, mode 3)
# and run it from its entry point. No BIOS, console or Ethernet needed.
# Uses the CPU debug tunnel (wrapper fix #12: --with-jtag-instruction, BSCANE2 chain 4).
#   tools/jtag_run.sh firmware.elf [entry]       entry defaults to the ELF entry point
#   tools/jtag_run.sh --gdb                       halt and serve gdb on :3333 (Ctrl-C to quit)
#   env JTAG_KHZ=<kHz> (default 3750) sets TCK (no effect on speed, ~90 KiB/s is
#   debug-protocol bound); NOVERIFY=1 skips the verify (NOT recommended, see below).
# Only one OpenOCD can hold the CH347: stop the JTAG console/jtagbone servers first.
#
# 2026-12-01: load_image occasionally lands a garbage word (values like 0x01380038)
# in the image -- seen twice, each time crashing the firmware later. So the image is
# verified after every load and reloaded (up to 3 tries) until it matches; the CPU is
# only started on a verified image.
set -e
CFG=$HOME/opt/openxc7-build/openocd_xc7_ch347.cfg
OCD=(/usr/bin/openocd -f "$CFG" -c "adapter speed ${JTAG_KHZ:-3750}" -c 'target create riscv.cpu.0 riscv -chain-position xc7.tap'
     -c 'riscv use_bscan_tunnel 6 1' -c init -c halt)
if [ "$1" = "--gdb" ]; then
    exec "${OCD[@]}"
fi
ELF=$(readlink -f "$1")
ENTRY=${2:-$(od -An -tx4 -j24 -N4 "$ELF" | tr -d ' ' | sed 's/^/0x/')}
for try in 1 2 3; do
    if [ -n "${NOVERIFY:-}" ]; then
        "${OCD[@]}" -c "load_image $ELF" -c shutdown 2>&1 | grep -E 'downloaded|Error' | grep -v 'No working memory' || true
        break
    fi
    out=$("${OCD[@]}" -c "load_image $ELF" -c "verify_image $ELF" -c shutdown 2>&1 || true)
    echo "$out" | grep -E 'downloaded|verified' || true
    if echo "$out" | grep -q '^verified' && ! echo "$out" | grep -qE '^diff |mismatch'; then
        break
    fi
    echo "$out" | grep -E '^diff ' | head -5
    echo "jtag_run: image did NOT verify (try $try/3)$( [ $try -lt 3 ] && echo ', reloading')" >&2
    [ $try = 3 ] && { echo "jtag_run: giving up, CPU left halted" >&2; exit 1; }
done
"${OCD[@]}" -c "reg pc $ENTRY" -c resume -c shutdown 2>&1 | grep -E 'Error|failed' || true
echo "started $ELF at $ENTRY"
