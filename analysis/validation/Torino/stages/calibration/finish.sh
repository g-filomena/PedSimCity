#!/bin/bash
# Night Calibration wave 1: waits for its drivers (1702992, 2048716), then scores and calibrates. Seed variance from Validation's
# default winter and summer sets (see PROTOCOL.md, 25 Nov).
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
RUNS=/mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration/data
FACTORS=distanceWeight,walkShareHalfDistance,emptyStreetWeight,emptyStreetRatio
fail() { echo "FAILED_B3 $1 $(date -Is)" >> SUMMARY; exit 1; }
while kill -0 1702992 2>/dev/null || kill -0 2048716 2>/dev/null; do sleep 60; done
$PY night_sweep_fast.py run design_B3.csv --repo /mnt/home/gabriele/checkouts/perf-b3w --parallel 8 --heap 40g > run_B3_w_c.log 2>&1
ready() { for r in $(tail -n +2 design_seed.csv | cut -d, -f1); do [ -f $RUNS/$r/data/edge_volume.csv ] || return 1; done; }
until ready || ! pgrep -f '[s]tage_b4_default.sh' > /dev/null; do sleep 60; done
ready || fail "seed runs missing"
sleep 300
$PY night_sweep.py sets design_seed.csv --out sets_seed.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_seed.csv --out scores_seed.csv > score_seed.log 2>&1
$PY -c "import pandas as pd; s = pd.read_csv('scores_seed.csv'); assert s.groupby('season').size().to_dict() == {'summer': 5, 'winter': 5}; assert s.sun.notna().all()" || fail "seed scores"
$PY night_sweep.py sets design_B3.csv --out sets_B3.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B3.csv --out scores_B3.csv > score_B3.log 2>&1 || fail "scores"
$PY night_calibrate.py scores_B3.csv --factors $FACTORS --seed-sd scores_seed.csv --out calib_B3 > calib_B3.txt 2>&1 || fail "calibration"
echo "Calibration wave 1 done $(date -Is) (calib_B3.txt)" >> SUMMARY
echo DONE_B3 >> SUMMARY
