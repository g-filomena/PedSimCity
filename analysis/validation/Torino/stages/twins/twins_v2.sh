#!/bin/bash
# Twins sharing random streams (~/checkouts/perf-twins): mvn test, a zero-arm smoke run that must match every
# leg, then night_twins.py's 30 runs and their gap. Log: SUMMARY_twins2; ends DONE / FAILED.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-27_paper-twins
export PATH=/mnt/home/gabriele/miniconda3/bin:$PATH
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
REPO=/mnt/home/gabriele/checkouts/perf-twins
LOG=SUMMARY_twins2
echo "start $(date -Is): $(cat $REPO/PROVENANCE_twins)" >> $LOG
(cd $REPO && cp cp.txt cp.keep && mvn -o -Pall-modules test 2>&1 | grep -E "Tests run:|ERROR|FAIL|BUILD" | tail -6; cp cp.keep cp.txt) >> $LOG 2>&1
mkdir -p logs_twins2
$PY - <<'PY' >> $LOG 2>&1 || { echo FAILED smoke >> $LOG; exit 1; }
import json, sys
from pathlib import Path
sys.path.insert(0, ".")
from night_twins import execute, ZERO, DATES, gap, exposure_table
repo = Path("/mnt/home/gabriele/checkouts/perf-twins")
cal = json.loads(Path("calib_B3/calibrated.json").read_text())
tag = "twins2smoke_zero_winter_s20261501"
print("smoke", execute((tag, DATES["winter"], 20261501, {**cal, **ZERO}), repo, "16g", Path("logs_twins2")))
row = gap(repo / "outputs" / tag / "trip_diagnostic.csv", exposure_table(repo / "src/main/resources/Torino_sidewalks"))
print({k: row[k] for k in ("legs_v", "legs_n", "matched", "same_route", "extra_m")})
ok = row["legs_v"] == row["legs_n"] == row["matched"] and row["same_route"] == 1.0
print("smoke", "PASSED" if ok else "FAILED")
sys.exit(0 if ok else 1)
PY
echo "smoke passed $(date -Is)" >> $LOG
$PY night_twins.py run --repo $REPO --calibrated calib_B3/calibrated.json --parallel 6 --heap 16g --logs logs_twins2 > run_twins2.log 2>&1
$PY night_twins.py gap --repo $REPO --resources $REPO/src/main/resources/Torino_sidewalks --out twins2.csv > twins2.txt 2>&1 || { echo FAILED gap >> $LOG; exit 1; }
echo "done $(date -Is) (twins2.txt)" >> $LOG
echo DONE >> $LOG
