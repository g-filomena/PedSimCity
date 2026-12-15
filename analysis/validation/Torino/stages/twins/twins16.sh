#!/bin/bash
# Waits for twins_v2.sh (SUMMARY_twins2 DONE or FAILED), then the 16 arms. Log SUMMARY_twins16.
set -uo pipefail
cd /mnt/home/gabriele/runs/Night/2026-11-27_paper-twins
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
until grep -qx -e DONE -e "FAILED.*" SUMMARY_twins2 2>/dev/null; do sleep 120; done
grep -q FAILED SUMMARY_twins2 && { echo "not started: twins2 failed $(date -Is)" >> SUMMARY_twins16; exit 1; }
echo "start $(date -Is): ~/checkouts/perf-twins, 16 arms x 5 seeds" >> SUMMARY_twins16
$PY twins16.py run 6 > run_twins16.log 2>&1
grep -h -c "no street is enclosed" logs_twins16/*enc4* 2>/dev/null | paste -sd+ | sed 's/^/enclosure-missing warnings: /' >> SUMMARY_twins16
$PY twins16.py gap > twins16.txt 2>&1 || { echo FAILED gap >> SUMMARY_twins16; exit 1; }
echo "done $(date -Is) (twins16.txt)" >> SUMMARY_twins16
echo DONE >> SUMMARY_twins16
