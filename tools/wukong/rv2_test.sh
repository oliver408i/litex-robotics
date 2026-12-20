#!/bin/bash
# Program a build over CH347 and test it from the RV2 (direct link; the PC's routed
# Etherbone path is unreliable): DDR3 readback, 100 DAU ops vs model, 12 s lvnd text run.
#   tools/rv2_test.sh <build dir name>     (needs /root/ebtools on the RV2, see netdisp_results.md)
cd ~/opt/openxc7-build
d=builds/$1; L=/workspace/vscode-linux/fpga-mcu/oss-cad-suite/oss-cad-suite/bin/openFPGALoader
sta=$(grep -E "Max frequency for clock +'basesoc_s7mmcm0_clkout_buf0'" $1.log | tail -1 | grep -oE '[0-9.]+ MHz' | head -1)
$L -c ch347_jtag $d/gateware/wukong_openxc7.bit >/dev/null 2>&1 || { echo "$1 program failed"; exit 1; }
sleep 30
scp -q $d/csr.csv root@192.168.0.224:/root/ebtools/csr_test.csv
ssh root@192.168.0.224 'cd /root/ebtools; E0=$(cat /sys/class/net/end1/statistics/rx_errors)
 m=$(PYTHONPATH=. timeout 60 python3 ddr3_check.py 2>&1 | grep -oE "^read 0: [0-9]+ bad words|Error" | head -1)
 t=$(PYTHONPATH=. timeout 200 python3 dau_test.py csr_test.csv --ops 100 2>&1 | grep -oE "[0-9]+/100 random ops match|stuck|Error" | head -1)
 r=$(cd /root/lvnd && timeout -s INT 12 ./lvnd benchmark -m text -c -E -t none 2>&1 | grep -oE "^lvnd\[text\]: [0-9.]+ frames/s|[0-9]+ short/lost frame replies \([0-9]+ flip timeouts\)" | tail -2 | tr "\n" " ")
 echo "DDR3: ${m:-?} | DAU: ${t:-failed} | lvnd: ${r:-?} | rxerr +$(( $(cat /sys/class/net/end1/statistics/rx_errors) - E0 ))"' | sed "s/^/$1  STA ${sta:-?}  /"
