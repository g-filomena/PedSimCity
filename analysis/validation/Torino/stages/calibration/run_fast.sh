#!/bin/bash
# Night Calibration wave 1, continued on e4187e6 + DestinationIndex without the routes export (25 Nov 2026).
# Half the remaining runs start at once, the other half when the old tree's jobs have ended.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
NEW=/mnt/home/gabriele/checkouts/perf-b3
RUNS=/mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration/data
FACTORS=distanceWeight,walkShareHalfDistance,emptyStreetWeight,emptyStreetRatio
echo "Calibration continued on the fast tree $(date -Is)" >> SUMMARY
$PY night_sweep_fast.py run design_B3_fast_a.csv --repo $NEW --parallel 4 --heap 40g > run_B3_fast_a.log 2>&1 &
A=$!
while pgrep -f 'pub/target/classes.*[o]utputTag=lhs_' > /dev/null; do sleep 60; done
$PY night_sweep_fast.py run design_B3_fast_b.csv --repo $NEW --parallel 4 --heap 40g > run_B3_fast_b.log 2>&1
wait $A
# anything left out: a run the old tree did not finish
$PY night_sweep_fast.py run design_B3.csv --repo $NEW --parallel 8 --heap 40g > run_B3_fast_c.log 2>&1
$PY night_sweep.py sets design_B3.csv --out sets_B3.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B3.csv --out scores_B3.csv > score_B3.log 2>&1
$PY -c "import pandas as pd; s = pd.read_csv('scores_B1.csv'); s[s.set_id.str.startswith('noise_p20_')].to_csv('scores_B1_p20.csv', index=False)"
$PY night_calibrate.py scores_B3.csv --factors $FACTORS --seed-sd scores_B1_p20.csv --out calib_B3 > calib_B3.txt 2>&1
echo "Calibration wave 1 done $(date -Is) (calib_B3.txt)" >> SUMMARY
echo DONE_B3 >> SUMMARY
