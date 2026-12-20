#!/bin/bash
# route_watchdog.sh <log> <build dir name>: kill nextpnr if Router2 is not converging (iter>=12 and overused>1000)
log=$1; dir=$2
while sleep 15; do
  grep -qE "fasm_sing_fix:|Traceback|^ERROR|: error:" "$log" && { echo "build ended"; tail -3 "$log"; exit 0; }
  l=$(grep -E "iter=[0-9]+ " "$log" | tail -1)
  it=$(sed -nE 's/.*iter=([0-9]+) .*/\1/p' <<<"$l"); ov=$(sed -nE 's/.* overused=([0-9]+) .*/\1/p' <<<"$l")
  if [ -n "$it" ] && [ "$it" -ge 12 ] && [ "$ov" -gt 1000 ]; then
    echo "DIVERGING: $l"; for p in $(pgrep -x nextpnr-himbaec); do readlink /proc/$p/cwd | grep -q "/$dir/" && kill $p; done; exit 1
  fi
done
