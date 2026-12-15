#!/bin/bash
# Night B3 (calibration, wave 1): Latin hypercube over the four factors B2 found influential on a
# calibration target, then history matching. Same tree and share as B2. See PROTOCOL.md, 24 Nov 2026.
# Waits for the Melbourne A3 screen to end, so it shares gdsl1 with A3-LL as B2 did with A2.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub
RUNS=$REPO/outputs/PedSimCityNight
FACTORS=distanceWeight,walkShareHalfDistance,emptyStreetWeight,emptyStreetRatio
until grep -qx DONE /mnt/home/gabriele/runs/CityImage/2026-11-15_melbourne-smoke/logs/SUMMARY_L; do sleep 600; done

# B2's code, unchanged: nothing under target/classes newer than B2's PROVENANCE
changed=$(find $REPO/target/classes -newer PROVENANCE -type f | wc -l)
if [ "$changed" -ne 0 ]; then
  echo "B3 not started $(date -Is): $changed class files in $REPO changed since B2" >> SUMMARY
  exit 1
fi
echo "B3 start $(date -Is): $(git -C $REPO log -1 --format=%h), factors $FACTORS" >> SUMMARY
$PY night_sweep.py design lhs --points 80 --share 0.20 --factors $FACTORS \
  --seasons winter,summer --out design_B3.csv >> SUMMARY 2>&1
$PY night_sweep.py run design_B3.csv --repo $REPO --parallel 8 --heap 40g > run_B3.log 2>&1
$PY night_sweep.py sets design_B3.csv --out sets_B3.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B3.csv --out scores_B3.csv > score_B3.log 2>&1
# seed variance: B1's five seeds at the share B3 runs at
$PY -c "import pandas as pd; s = pd.read_csv('scores_B1.csv'); s[s.set_id.str.startswith('noise_p20_')].to_csv('scores_B1_p20.csv', index=False)"
$PY night_calibrate.py scores_B3.csv --factors $FACTORS --seed-sd scores_B1_p20.csv --out calib_B3 > calib_B3.txt 2>&1
echo "B3 wave 1 done $(date -Is) (calib_B3.txt)" >> SUMMARY
echo DONE_B3 >> SUMMARY
