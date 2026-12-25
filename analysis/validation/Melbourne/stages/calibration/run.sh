#!/bin/bash
# Calibration (PROTOCOL.md, 26 Nov 2026 entry): first VISTA comparison re-run for bare DISTANT_LANDMARKS on the
# length-neutral cost (~/checkouts/pub3 = ~/checkouts/pub2 + DijkstraGlobalLandmarks from 6dba442), then, if the two
# best floor-area models are still LOCAL_LANDMARKS_DISTANCE and LOCAL_LANDMARKS_ANGULAR, a Latin
# hypercube for each (100 points x seeds 101-103, VISTA lengths, floor-area OD) run from ~/checkouts/pub2,
# scored and calibrated leave-one-block-out with Sobol indices.
set -uo pipefail
cd /mnt/home/gabriele/runs/PedSimCityImage/2026-11-26_melbourne-calibration
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
SCORE="--targets data/sensor_targets_2025.csv --link data/sensor_edge_link.csv --blocks data/sensor_blocks.csv"
LOG=SUMMARY_A4

echo "VISTA comparison, DISTANT_LANDMARKS start $(date -Is): ~/checkouts/pub3" >> $LOG
$PY - <<'PY' >> $LOG 2>&1
import pandas as pd
d = pd.read_csv("design_A2L.csv")
d["scenarios"] = "DISTANT_LANDMARKS"
d["run_id"] = d.run_id.str.replace("elem_", "elemDL_", regex=False)
d.to_csv("design_A2L_DL.csv", index=False)
print(f"{len(d)} runs -> design_A2L_DL.csv")
PY
$PY cityimage_sweep.py run design_A2L_DL.csv --repo /mnt/home/gabriele/checkouts/pub3 --parallel 12 --heap 8g > run_A2L_DL.log 2>&1
$PY cityimage_sweep.py score design_A2L_DL.csv --repo /mnt/home/gabriele/checkouts/pub3 $SCORE --out scores_A2L_DL.csv >> $LOG 2>&1
$PY - <<'PY' >> $LOG 2>&1
import pandas as pd, sys
d = pd.concat([pd.read_csv("design_A2L.csv"), pd.read_csv("design_A2L_DL.csv")])
old = pd.read_csv("scores_A2L.csv")
s = pd.concat([old[old.scenario != "DISTANT_LANDMARKS"], pd.read_csv("scores_A2L_DL.csv")])
s = s.merge(d[["run_id", "weighted"]], on="run_id")
for w, g in s.groupby("weighted"):
    t = g.groupby("scenario").all_kendall.agg(["mean", "std", "count"]).sort_values("mean", ascending=False)
    print(f"VISTA comparison with DISTANT_LANDMARKS re-run, weighted={w}\n{t.round(4).to_string()}")
    if str(w).lower() == "true":
        top = list(t.index[:2])
print("top two (floor-area):", ",".join(top))
open("A4_top2.txt", "w").write(",".join(top))
PY
echo "VISTA comparison, DISTANT_LANDMARKS done $(date -Is)" >> $LOG
if [ "$(cat A4_top2.txt)" != "LOCAL_LANDMARKS_DISTANCE,LOCAL_LANDMARKS_ANGULAR" ]; then
  echo "Calibration held: the two best are $(cat A4_top2.txt), not the pair Calibration was set up for" >> $LOG
  echo HELD >> $LOG; exit 0
fi

PA=localLandmarkThresholdCommunity,distanceNodeLandmark,salientNodesPercentile,wayfindingEasinessThresholdCommunity
PD=perceptionErrorSD
echo "Calibration start $(date -Is): ~/checkouts/pub2; LOCAL_LANDMARKS_ANGULAR over $PA; LOCAL_LANDMARKS_DISTANCE over $PD" >> $LOG
$PY cityimage_sweep.py design lhs --scenario LOCAL_LANDMARKS_ANGULAR --parameters $PA --points 100 --seeds 3 \
  --trips 8000 --route-lengths walkLengths --out design_A4_LLA.csv >> $LOG 2>&1
$PY cityimage_sweep.py design lhs --scenario LOCAL_LANDMARKS_DISTANCE --parameters $PD --points 100 --seeds 3 \
  --trips 8000 --route-lengths walkLengths --out design_A4_LLD.csv >> $LOG 2>&1
$PY -c "import pandas as pd; pd.concat([pd.read_csv('design_A4_LLA.csv'), pd.read_csv('design_A4_LLD.csv')]).to_csv('design_A4.csv', index=False)"
$PY cityimage_sweep.py run design_A4.csv --repo /mnt/home/gabriele/checkouts/pub2 --parallel 12 --heap 8g > run_A4.log 2>&1
$PY cityimage_sweep.py score design_A4.csv --repo /mnt/home/gabriele/checkouts/pub2 $SCORE --out scores_A4.csv >> $LOG 2>&1
mkdir -p calib_A4
$PY cityimage_calibrate.py design_A4.csv scores_A4.csv --scenario LOCAL_LANDMARKS_ANGULAR --parameters $PA \
  --defaults design_A2L.csv,scores_A2L.csv --out calib_A4 >> $LOG 2>&1
$PY cityimage_calibrate.py design_A4.csv scores_A4.csv --scenario LOCAL_LANDMARKS_DISTANCE --parameters $PD \
  --defaults design_A2L.csv,scores_A2L.csv --out calib_A4 >> $LOG 2>&1
echo "Calibration done $(date -Is)" >> $LOG
echo DONE_A4 >> $LOG
