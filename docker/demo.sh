#!/bin/bash
# Headless demo. Usage: demo.sh [quick|full|table1|seq39]
#   quick  main1 (data_6666, DInCIKFc) against the authors' curve; main2 for
#          the YCB-Video sequences 07, 22 and 27
#   full   the same, and all the methods of Table I for both simulations
#   table1 methods 1 and 2 of Simulation 1 with the fixed CI weight 0.99999 in
#          place of 0.9994 (in a copy): this gives the values of Table I
#   seq39  main2 for YCB-Video sequence 39, as released and with the
#          communication between the robots switched on
# The limits were written before the first run and are explained in check.py.
set -euo pipefail
mode=${1:-quick}
out=${DINCI_OUT:-$(mktemp -d)}
cd /opt/dincikf
export DINCI_OUT="$out"

run() { # tag, main script, data set, methods, further options of prepare.py
  local tag=$1 main=$2 data=$3 methods=$4
  shift 4
  python3 /opt/docker/prepare.py "$main.m" "run_$tag.m" "$data" "$methods" "$@"
  DINCI_TAG=$tag octave-cli --no-gui -q --eval \
    "warning('off', 'Octave:shadowed-function'); addpath /opt/docker/shims; run_$tag; run /opt/docker/evaluate.m" > "$out/$tag.log" 2>&1 \
    || { tail -n 20 "$out/$tag.log"; echo "[demo] RESULT: FAIL ($tag stopped)"; exit 1; }
  grep '^\[eval\]' "$out/$tag.log"
}

if [ "$mode" = table1 ]; then
  copy=$(mktemp -d)
  cp -r . "$copy"
  cd "$copy"
  sed -i 's/^omega=0.9994;/omega=0.99999;/' CI/conventionalCI.m
  grep -q '^omega=0.99999;' CI/conventionalCI.m
  run table1 main1 data_6666 11000
  echo "[demo] paper, Table I: DInCIKFc .509 .038 .081 .073 .167 avg .173; DInCIKF .629 .039 .084 .073 .167 avg .198"
  exit 0
fi

if [ "$mode" = seq39 ]; then
  run ycb39 main2 ycbvnimu39 10000
  echo "[demo] stored result of the authors (realdataresults/ycbvnimu39): pos .1907 .1985 .0364 avg .1419 rot .3887 .4950 .0702 avg .3179"
  run ycb39comm main2 ycbvnimu39 10000 --replace 'IF_CI=0;' 'IF_CI=1;' --replace 'IF_CONSENSUS=0;' 'IF_CONSENSUS=1;'
  exit 0
fi

for seq in 7 22 27f; do
  run "ycb$seq" main2 "ycbvnimu$seq" 10000
done
if [ "$mode" = full ]; then
  run sim1 main1 data_6666 11110
  run sim2 main1 cooldata 11110 --bias3 1
else
  run sim1 main1 data_6666 10000
fi
python3 /opt/docker/pdf_curve.py reference/data_6666rmse.pdf 2000 0.8 0.02 -o "$out/reference"
python3 /opt/docker/compare_curve.py "$out/sim1_method1.csv" "$out/reference_0.csv" | tee "$out/reference.log"
python3 /opt/docker/check.py "$out" "$mode"
