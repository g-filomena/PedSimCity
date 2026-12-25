#!/bin/bash
# Night Validation, default arm only (40 runs; autumn 29 Oct and 2 Nov). Spring and autumn are run, not scored.
cd /mnt/home/gabriele/runs/Night/2026-11-25_paper-validation
export JAVA=/usr/local/software/java/jdk-21.0.6/bin/java
run() { nice -n 10 /mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python night_sweep_fast.py run $1 --repo /mnt/home/gabriele/checkouts/perf-b3w --parallel 2 --heap 40g; }
run design_B4_default_rest.csv > run_B4_default_2.log 2>&1
run design_B4_default.csv > run_B4_default_3.log 2>&1
echo "DONE_B4_default $(date -Is)" >> SUMMARY
