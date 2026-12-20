#!/bin/bash
# Test each bitstream of a seed sweep as it finishes: program, wait for the BIOS,
# DDR3 write/readback (tools/ddr3_check.py), 100 random DAU ops (tools/dau_test.py).
#   tools/seed_sweep_test.sh <dir prefix> <seeds...>
#   e.g. tools/seed_sweep_test.sh vexii_fb600g_90s 1 2 3 4
# Build dirs: builds/<prefix><seed>, logs: <prefix><seed>.log. Results appended to
# sweep_<prefix>.txt (in ~/opt/openxc7-build). Gives up after 2 h.
cd ~/opt/openxc7-build
PRE=$1; shift; SEEDS="$*"
P=/workspace/vscode-linux/fpga-mcu/.venv/bin/python
L=/workspace/vscode-linux/fpga-mcu/oss-cad-suite/oss-cad-suite/bin/openFPGALoader
OUT=sweep_$PRE.txt
tested=""; t0=$(date +%s)
while [ $(( $(date +%s) - t0 )) -lt 7200 ]; do
  for n in $SEEDS; do
    case " $tested " in *" $n "*) continue;; esac
    d=builds/$PRE$n; log=$PRE$n.log
    if [ -f $d/gateware/wukong_openxc7.bit ]; then
      tested="$tested $n"
      sta=$(grep -E "Max frequency for clock +'basesoc_s7mmcm0_clkout_buf0'" $log | tail -1 | grep -oE '[0-9.]+ MHz' | head -1)
      $L -c ch347_jtag $d/gateware/wukong_openxc7.bit >/dev/null 2>&1; sleep 30   # BIOS DDR3 init + memtest can take >14 s (seen 2026-12-02)
      m=$(timeout 60 $P tools/ddr3_check.py 2>&1 | grep -E "^read 0|Exception" | head -1 | grep -oE '[0-9]+ bad words|Exception' )
      t=$(timeout 240 $P tools/dau_test.py $d/csr.csv --ops 100 2>&1 | grep -oE '[0-9]+/100 random ops match|stuck' | head -1)
      echo "$PRE$n  STA ${sta:-?}  DDR3: ${m:-?}  DAU: ${t:-failed}" | tee -a $OUT
    elif grep -qE "^Traceback|^ERROR:" $log 2>/dev/null; then
      tested="$tested $n"; echo "$PRE$n  build error" | tee -a $OUT
    fi
  done
  [ $(echo $tested | wc -w) = $(echo $SEEDS | wc -w) ] && break
  sleep 20
done
echo "sweep done:$tested"
