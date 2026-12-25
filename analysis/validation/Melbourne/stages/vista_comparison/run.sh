#!/bin/bash
# Melbourne with VISTA route lengths, from ~/checkouts/pub2: the comparison of elements, that of barriers, Sensitivity (Morris).
# N = 8000 from Variability. See PROTOCOL.md, entry of 15 Nov 2026.
set -uo pipefail
cd /mnt/home/gabriele/runs/PedSimCityImage/2026-11-17_melbourne-vista-comparison
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub2
SCORE="--repo $REPO --targets data/sensor_targets_2025.csv --link data/sensor_edge_link.csv --blocks data/sensor_blocks.csv"
L="--trips 8000 --route-lengths walkLengths"
stage() {  # name design-args...
  local name=$1; shift
  echo "$name start $(date -Is)" >> SUMMARY_L
  $PY cityimage_sweep.py design "$@" $L --out design_$name.csv >> SUMMARY_L 2>&1
  $PY cityimage_sweep.py run design_$name.csv --repo $REPO --parallel 12 --heap 8g > run_$name.log 2>&1
  $PY cityimage_sweep.py score design_$name.csv $SCORE --out scores_$name.csv >> SUMMARY_L 2>&1
  echo "$name done $(date -Is)" >> SUMMARY_L
}
stage A2L elements --seeds 10
stage A2b barriers --seeds 10
stage A3 morris --trajectories 20
$PY cityimage_sweep.py morris design_A3.csv scores_A3.csv --out morris_A3.csv >> SUMMARY_L 2>&1
echo DONE >> SUMMARY_L
