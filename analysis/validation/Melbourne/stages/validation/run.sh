#!/bin/bash
# Validation (PROTOCOL.md, Stages and the 15 Nov entry): waits for DONE_A4 in SUMMARY_A4, then default,
# calibrated and null models at seeds 201-220, plus each model at each fold's point for 5 seeds,
# from ~/checkouts/pub2 with VISTA lengths and floor-area OD; scored on the 2025 weekday 07-19 target (with
# held-out blocks), 2025 weekday all day, Saturday and Sunday, and the 2026 targets.
set -uo pipefail
cd /mnt/home/gabriele/runs/PedSimCityImage/2026-11-28_melbourne-validation
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub2
LOG=SUMMARY_A5
LINK="--link data/sensor_edge_link.csv --blocks data/sensor_blocks.csv"
until grep -qx -e DONE_A4 -e HELD SUMMARY_A4 2>/dev/null; do sleep 600; done
grep -qx HELD SUMMARY_A4 && { echo "Validation not started: Calibration held $(date -Is)" >> $LOG; exit 0; }
$PY -c "import json,sys; c=json.load(open('calib_A4/calibrated.json')); m={'LOCAL_LANDMARKS_DISTANCE','LOCAL_LANDMARKS_ANGULAR'}; sys.exit(0 if m <= set(c) else 1)" \
  || { echo "FAILED_A5 calibrated.json lacks a model $(date -Is)" >> $LOG; exit 1; }
echo "Validation start $(date -Is): ~/checkouts/pub2, $(tr -d '\n ' < calib_A4/calibrated.json)" >> $LOG
$PY cityimage_sweep.py design validate --calibrated calib_A4/calibrated.json --seeds 20 --fold-seeds 5 \
  --trips 8000 --route-lengths walkLengths --out design_A5.csv >> $LOG 2>&1
$PY cityimage_sweep.py run design_A5.csv --repo $REPO --parallel 12 --heap 8g > run_A5.log 2>&1
for year in 2025 2026; do
  for target in "weekday 7-19" "weekday all" "saturday all" "sunday all"; do
    set -- $target
    $PY cityimage_sweep.py score design_A5.csv --repo $REPO --targets data/sensor_targets_$year.csv $LINK \
      --daytype $1 --hours $2 --out scores_A5_${year}_$1_$2.csv >> $LOG 2>&1
  done
done
echo "Validation done $(date -Is)" >> $LOG
echo DONE_A5 >> $LOG
