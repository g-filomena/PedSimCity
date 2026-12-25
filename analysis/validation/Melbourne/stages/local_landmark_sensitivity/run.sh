#!/bin/bash
# Sensitivity of the local landmarks: Morris on the local-landmark models (LOCAL_LANDMARKS_DISTANCE and _ANGULAR), over the five parameters that act on them.
# Starts once Sensitivity (stage_a2L.sh) has written DONE. See PROTOCOL.md, entry of 24 Nov 2026.
set -uo pipefail
cd /mnt/home/gabriele/runs/PedSimCityImage/2026-11-24_melbourne-landmark-sensitivity
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub2
SCORE="--repo $REPO --targets data/sensor_targets_2025.csv --link data/sensor_edge_link.csv --blocks data/sensor_blocks.csv"
until grep -qx DONE SUMMARY_L; do sleep 600; done
name=A3LL
echo "$name start $(date -Is)" >> SUMMARY_LL
$PY cityimage_sweep.py design morris --trajectories 20 --trips 8000 --route-lengths walkLengths \
  --scenarios LOCAL_LANDMARKS_DISTANCE,LOCAL_LANDMARKS_ANGULAR --prefix morrisLL \
  --parameters salientNodesPercentile,localLandmarkThresholdCommunity,distanceNodeLandmark,wayfindingEasinessThresholdCommunity,perceptionErrorSD \
  --out design_$name.csv >> SUMMARY_LL 2>&1
$PY cityimage_sweep.py run design_$name.csv --repo $REPO --parallel 12 --heap 8g > run_$name.log 2>&1
$PY cityimage_sweep.py score design_$name.csv $SCORE --out scores_$name.csv >> SUMMARY_LL 2>&1
$PY cityimage_sweep.py morris design_$name.csv scores_$name.csv --out morris_$name.csv >> SUMMARY_LL 2>&1
echo "$name done $(date -Is)" >> SUMMARY_LL
echo DONE >> SUMMARY_LL
