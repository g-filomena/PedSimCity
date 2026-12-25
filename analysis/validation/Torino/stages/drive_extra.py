"""Third driver: runs the tails of the Calibration and Validation-default lists that their own drivers reach last.

Skips a run whose volumes exist or whose tag a JVM is already running, so it never starts a run twice.
"""
import concurrent.futures
import subprocess
import sys
import time
from pathlib import Path

import pandas as pd

sys.path.insert(0, "/mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration/logs")
from night_sweep_fast import command, volumes  # noqa: E402

REPO = Path("/mnt/home/gabriele/checkouts/perf-b3w")
LOGS = Path("/mnt/home/gabriele/runs/Night/2026-11-25_paper-validation/logs")
ORDER = ["val_default_autumn_sun_s4", "val_default_autumn_wed_s4",
         "lhs_073_winter_sun", "lhs_073_summer_sun", "lhs_074_winter_sun", "lhs_074_summer_sun",
         "lhs_077_winter_wed", "lhs_077_summer_wed",
         "lhs_075_winter_sun", "lhs_075_summer_sun",
         "lhs_078_winter_wed", "lhs_078_summer_wed",
         "lhs_076_winter_sun", "lhs_076_summer_sun",
         "lhs_079_winter_wed", "lhs_079_summer_wed",
         "lhs_077_winter_sun", "lhs_077_summer_sun", "lhs_078_winter_sun", "lhs_078_summer_sun",
         "lhs_079_winter_sun", "lhs_079_summer_sun"]

d = "/mnt/home/gabriele/runs/Night/2026-11-25_paper-validation/"
rows = {r.run_id: r for f in ("design_B3.csv", "design_B4_default_rest.csv")
        for r in pd.read_csv(d + f).itertuples(index=False)}


def running(tag: str) -> bool:
    ps = subprocess.run(["ps", "-eo", "args"], capture_output=True, text=True).stdout
    return f"--outputTag={tag} " in ps or ps.rstrip().endswith(f"--outputTag={tag}") or f"--outputTag={tag}\n" in ps


def execute(tag: str):
    r = rows[tag]
    if volumes(REPO, tag).exists() or running(tag):
        return tag, "skipped", 0.0
    start = time.time()
    with (LOGS / f"{tag}.log").open("w") as handle:
        code = subprocess.run(command(r, REPO, "40g"), cwd=REPO, stdout=handle, stderr=subprocess.STDOUT).returncode
    return tag, f"rc={code}", time.time() - start


with concurrent.futures.ThreadPoolExecutor(max_workers=int(sys.argv[1])) as pool:
    futures = [pool.submit(execute, t) for t in ORDER]
    for n, f in enumerate(concurrent.futures.as_completed(futures), start=1):
        tag, status, seconds = f.result()
        print(f"{time.strftime('%d %H:%M:%S')} [{n}/{len(ORDER)}] {tag} {status} {seconds:.0f}s", flush=True)
