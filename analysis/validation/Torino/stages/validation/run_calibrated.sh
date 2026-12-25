#!/bin/bash
# Night Validation: calibrated arm (40 runs, calib_B3/calibrated.json) and the A/B twins (30 runs) side by side,
# then both arms scored, PROTOCOL.md's Validation rule (night_b4.py) and the twins' gap. Ends with DONE_B4 in SUMMARY.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-25_paper-validation
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/perf-b3w
RUNS=/mnt/home/gabriele/runs/Night/2026-11-25_paper-validation/data
fail() { echo "FAILED_B4 $1 $(date -Is)" >> SUMMARY; exit 1; }
echo "Validation calibrated arm and twins start $(date -Is): perf/b3w, $(tr -d '\n' < calib_B3/calibrated.json)" >> SUMMARY

$PY night_sweep_fast.py run design_B4_calibrated.csv --repo $REPO --parallel 8 --heap 40g > run_B4_calibrated.log 2>&1 &
CAL=$!
$PY night_twins.py run --repo $REPO --calibrated calib_B3/calibrated.json --parallel 4 --heap 16g --logs logs > run_twins.log 2>&1 &
TWI=$!
wait $CAL
for r in $(tail -n +2 design_B4_calibrated.csv | cut -d, -f1); do [ -f $RUNS/$r/data/edge_volume.csv ] || fail "missing $r"; done

$PY - <<'EOF' || fail "sets"
import pandas as pd
pd.concat([pd.read_csv("design_B4_default.csv"), pd.read_csv("design_B4_calibrated.csv")]).to_csv("design_B4.csv", index=False)
EOF
$PY night_sweep.py sets design_B4.csv --out sets_B4.csv || fail "sets"
$PY - <<'EOF' || fail "split"
import pandas as pd
s = pd.read_csv("sets_B4.csv")
for i in range(4):
    s.iloc[i::4].to_csv(f"sets_B4_{i}.csv", index=False)
EOF
SCORERS=""
for i in 0 1 2 3; do
  $PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B4_$i.csv --out scores_B4_$i.csv > score_B4_$i.log 2>&1 &
  SCORERS="$SCORERS $!"
done
for p in $SCORERS; do wait $p || fail "scores (pid $p)"; done
$PY - <<'EOF' || fail "scores"
import pandas as pd
s = pd.concat([pd.read_csv(f"scores_B4_{i}.csv") for i in range(4)]).sort_values("set_id")
assert len(s) == 40, len(s)
s.to_csv("scores_B4.csv", index=False)
EOF
$PY night_b4.py scores_B4.csv --seed-sd scores_seed.csv --out b4 > b4.txt 2>&1 || fail "rule"
echo "Validation scored $(date -Is): $(tail -1 b4.txt)" >> SUMMARY

wait $TWI
$PY night_twins.py gap --repo $REPO --resources $REPO/src/main/resources/Torino_sidewalks --out twins.csv > twins.txt 2>&1 || fail "twins gap"
echo "Validation twins done $(date -Is) (twins.txt)" >> SUMMARY
echo DONE_B4 >> SUMMARY
