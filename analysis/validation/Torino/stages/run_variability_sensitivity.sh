#!/bin/bash
# Night Variability (seed noise by scale) then Sensitivity (Morris) at the share Variability selects. See PROTOCOL.md.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-15_paper-variability
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/pub
RUNS=$REPO/outputs/PedSimCityNight
cp /mnt/home/gabriele/runs/PedSimCityImage/2026-11-15_melbourne-series-common/logs/pub_PROVENANCE PROVENANCE
echo "Variability start $(date -Is)" >> SUMMARY
$PY night_sweep.py design noise --seeds 5 --shares 0.05,0.10,0.20 --out design_B1.csv
$PY night_sweep.py run design_B1.csv --repo $REPO --parallel 8 --heap 40g > run_B1.log 2>&1
$PY night_sweep.py sets design_B1.csv --out sets_B1.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B1.csv --out scores_B1.csv > score_B1.log 2>&1
SHARE=$($PY - <<'PYEOF'
import pandas as pd
s = pd.read_csv("scores_B1.csv")
s["share"] = s.set_id.str.extract(r"_p(\d+)_")[0].astype(int) / 100
sd = s.groupby("share")[["women_change_sim", "rho_total_night", "rho_total_day", "centre_ratio_day_sim",
                         "dim10_gap", "cuebiq_rho_night"]].std()
mean = s.groupby("share")[["women_change_sim", "rho_total_night", "rho_total_day", "centre_ratio_day_sim",
                           "dim10_gap", "cuebiq_rho_night"]].mean()
with open("B1_noise.txt", "w") as f:
    f.write("seed SD by share\n" + sd.to_string() + "\n\nmean by share\n" + mean.to_string() + "\n")
ok = sd[(sd.women_change_sim < 0.002) & (sd.rho_total_night < 0.01)]
print(ok.index.min() if len(ok) else sd.index.max())
PYEOF
)
echo "Variability done $(date -Is): share=$SHARE (B1_noise.txt)" >> SUMMARY
$PY night_sweep.py design morris --trajectories 10 --share $SHARE --out design_B2.csv
$PY night_sweep.py run design_B2.csv --repo $REPO --parallel 8 --heap 40g > run_B2.log 2>&1
$PY night_sweep.py sets design_B2.csv --out sets_B2.csv
$PY night_score.py score geometry_sidewalks.pkl --runs $RUNS --sets sets_B2.csv --out scores_B2.csv > score_B2.log 2>&1
$PY night_sweep.py morris scores_B2.csv --out effects_B2.csv > effects_B2.txt 2>&1
echo "Sensitivity done $(date -Is)" >> SUMMARY
echo DONE >> SUMMARY
