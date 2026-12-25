#!/bin/bash
# Melbourne Variability (convergence) then Comparison (elements) at the trips Variability selects. See PROTOCOL.md.
set -uo pipefail
cd /mnt/home/gabriele/runs/PedSimCityImage/2026-11-15_melbourne-variability
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
SCORE="--repo /mnt/home/gabriele/checkouts/pub --targets data/sensor_targets_2025.csv --link data/sensor_edge_link.csv --blocks data/sensor_blocks.csv"
cp /mnt/home/gabriele/runs/PedSimCityImage/2026-11-15_melbourne-series-common/logs/pub_PROVENANCE PROVENANCE
echo "Variability start $(date -Is)" >> SUMMARY
$PY cityimage_sweep.py design convergence --seeds 5 --out design_A1.csv
$PY cityimage_sweep.py run design_A1.csv --repo /mnt/home/gabriele/checkouts/pub --parallel 12 --heap 8g > run_A1.log 2>&1
$PY cityimage_sweep.py score design_A1.csv $SCORE --out scores_A1.csv >> SUMMARY 2>&1
N=$($PY - <<'PYEOF'
import pandas as pd
s = pd.read_csv("scores_A1.csv").merge(pd.read_csv("design_A1.csv")[["run_id", "trips"]], on="run_id")
sd = s.groupby(["trips", "scenario"]).all_kendall.std().groupby("trips").max()
print(sd.to_string(), file=open("A1_seed_sd.txt", "w"))
ok = sd[sd < 0.02 / 3]
print(int(ok.index.min()) if len(ok) else int(sd.index.max()))
PYEOF
)
echo "Variability done $(date -Is): trips per run N=$N (max seed SD of tau-b per N in A1_seed_sd.txt)" >> SUMMARY
$PY cityimage_sweep.py design elements --seeds 10 --trips $N --out design_A2.csv
$PY cityimage_sweep.py run design_A2.csv --repo /mnt/home/gabriele/checkouts/pub --parallel 12 --heap 8g > run_A2.log 2>&1
$PY cityimage_sweep.py score design_A2.csv $SCORE --out scores_A2.csv >> SUMMARY 2>&1
echo "Comparison done $(date -Is)" >> SUMMARY
echo DONE >> SUMMARY
