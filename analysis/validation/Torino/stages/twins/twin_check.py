"""Zero-weight twins, 10 more winter seeds: as built, and with the labels swapped (~/checkouts/perf-swap)."""
import concurrent.futures, json, sys
from pathlib import Path
sys.path.insert(0, "/mnt/home/gabriele/runs/Night/2026-11-27_paper-twins/logs")
from night_twins import execute, ZERO, DATES
cal = json.loads(Path("/mnt/home/gabriele/runs/Night/2026-11-24_paper-calibration/results/calib_B3/calibrated.json").read_text())
cal = cal.get("point", cal) if isinstance(cal, dict) else cal
factors = {**cal, **ZERO}
logs = Path("/mnt/home/gabriele/runs/Night/2026-11-27_paper-twins/results/twin_check/logs")
items = []
for seed in range(20261506, 20261516):
    for repo, arm in ((Path("/mnt/home/gabriele/checkouts/perf-b3w"), "asbuilt"), (Path("/mnt/home/gabriele/checkouts/perf-swap"), "swapped")):
        items.append((repo, (f"twincheck_{arm}_winter_s{seed}", DATES["winter"], seed, factors)))
print("factors", factors, flush=True)
with concurrent.futures.ThreadPoolExecutor(6) as pool:
    for tag, code in pool.map(lambda it: execute(it[1], it[0], "16g", logs), items):
        print(tag, code, flush=True)
