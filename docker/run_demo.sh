#!/bin/bash
# Runs PBACalib calibration in Octave on real/scene2 and/or a simulated set.
# Usage: run_demo.sh [all|real|simu] [noise-0.02]
what=${1:-all}; noise=${2:-noise-0.02}
D=/data; mkdir -p $D/out
need=$D/real/scene2/models/points3D.txt
[ "$what" != real ] && need="$need $D/simu/$noise/models/points3D.txt"
for f in $need; do [ -f $f ] || { bash /opt/demo/fetch_data.sh $D; break; }; done
rc=0; res=()
run() {  # mode dir
  echo "================ $1: $2 ================"
  PBA_MODE=$1 PBA_DATA=$2 PBA_OUT=$D/out octave-cli --no-gui /opt/demo/run_calib.m 2>&1 | tee /tmp/log_$1.txt
  if grep -q "\[demo\] RESULT: PASS" /tmp/log_$1.txt; then res+=("$1:PASS"); else res+=("$1:FAIL"); rc=1; fi
}
[ "$what" = all -o "$what" = real ] && run real $D/real/scene2
[ "$what" = all -o "$what" = simu ] && run simu $D/simu/$noise
echo "[demo] summary: ${res[*]}"
[ $rc -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $rc
