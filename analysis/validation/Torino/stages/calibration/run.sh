#!/bin/bash
# Night Calibration, wave 1: Latin hypercube over the four factors Sensitivity found influential on a
# calibration target, then history matching. Same tree and share as Sensitivity. See PROTOCOL.md, 24 Nov 2026.
# Waits for the Melbourne Sensitivity screen to end, so it shares gdsl1 with the local-landmark one, as Sensitivity did with Melbourne's Comparison.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub
RUNS=$REPO/outputs/PedSimCityNight
FACTORS=distanceWeight,walkShareHalfDistance,emptyStreetWeight,emptyStreetRatio
until grep -qx DONE /mnt/home/gabriele/runs/PedSimCityImage/2026-11-15_melbourne-smoke/logs/SUMMARY_L; do sleep 600; done

# Sensitivity's code, unchanged: nothing under target/classes newer than Sensitivity's PROVENANCE
changed=$(find $REPO/target/classes -newer PROVENANCE -type f | wc -l)
if [ "$changed" -ne 0 ]; then
  echo "Calibration not started $(date -Is): $changed class files in $REPO changed since Sensitivity" >> SUMMARY
  exit 1
fi
echo "Calibration start $(date -Is): $(git -C $REPO log -1 --format=%h), factors $FACTORS" >> SUMMARY
$PY night_sweep.py design lhs --points 80 --share 0.20 --factors $FACTORS \
  --seasons winter,summer --out design_B3.csv >> SUMMARY 2>&1
$PY night_sweep.py run design_B3.csv --repo $REPO --parallel 8 --heap 40g > run_B3.log 2>&1
$PY night_sweep.py sets design_B3.csv --out sets_B3.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B3.csv --out scores_B3.csv > score_B3.log 2>&1
# seed variance: Variability's five seeds at the share Calibration runs at
$PY -c "import pandas as pd; s = pd.read_csv('scores_B1.csv'); s[s.set_id.str.startswith('noise_p20_')].to_csv('scores_B1_p20.csv', index=False)"
$PY night_calibrate.py scores_B3.csv --factors $FACTORS --seed-sd scores_B1_p20.csv --out calib_B3 > calib_B3.txt 2>&1
echo "Calibration wave 1 done $(date -Is) (calib_B3.txt)" >> SUMMARY
echo DONE_B3 >> SUMMARY
