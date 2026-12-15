"""The 16 twin arms of the paper's table (Torino, centreline network), repeated with twins that share
their random streams (~/checkouts/perf-twins). Same arms, dates, seeds and pairs as ~/runs/Night/2026-11-09_twins-first-series/logs/twins3 (9-10 Nov).

    python twins16.py run     # 80 runs
    python twins16.py gap     # twins16.csv and the table, mean +/- SE over seeds
"""
import concurrent.futures, os, subprocess, sys
from pathlib import Path
import pandas as pd
sys.path.insert(0, "/mnt/home/gabriele/runs/Night/2026-11-27_paper-twins/logs")
from night_twins import gap, exposure_table

REPO = Path("/mnt/home/gabriele/checkouts/perf-twins")
LOGS = Path("/mnt/home/gabriele/runs/Night/2026-11-27_paper-twins/logs/logs_twins16")
SEEDS = range(20261007, 20261012)
TERMS = ["darkness", "parkWater", "enclosure", "emptyStreet"]
ARMS = {  # arm: (date, {term: (vulnerable, non-vulnerable)})
    "zero": ("2026-12-21", {}),
    "default": ("2026-12-21", {t: (1, 0.5) for t in TERMS}),
    "light1": ("2026-12-21", {"darkness": (1, 0.5)}),
    "light4": ("2026-12-21", {"darkness": (4, 2)}),
    "pw1": ("2026-12-21", {"parkWater": (1, 0.5)}),
    "pw4": ("2026-12-21", {"parkWater": (4, 2)}),
    "pw10": ("2026-12-21", {"parkWater": (1, 0)}),
    "enc1": ("2026-12-21", {"enclosure": (1, 0.5)}),
    "enc4": ("2026-12-21", {"enclosure": (4, 2)}),
    "eye1": ("2026-12-21", {"emptyStreet": (1, 0.5)}),
    "eye4": ("2026-12-21", {"emptyStreet": (4, 2)}),
    "szero": ("2026-06-21", {}),
    "sdefault": ("2026-06-21", {t: (1, 0.5) for t in TERMS}),
    "slight4": ("2026-06-21", {"darkness": (4, 2)}),
    "senc4": ("2026-06-21", {"enclosure": (4, 2)}),
    "seye4": ("2026-06-21", {"emptyStreet": (4, 2)}),
}


def tag(arm, seed):
    return f"twins16_{arm}_s{seed}"


def execute(arm, seed):
    out = REPO / "outputs" / tag(arm, seed) / "trip_diagnostic.csv"
    if out.exists():
        return tag(arm, seed), 0
    date, weights = ARMS[arm]
    cp = f"{REPO / 'target' / 'classes'}:{(REPO / 'cp.txt').read_text().strip()}"
    cmd = [os.environ.get("JAVA", "java"), "-Xmx16g", "-cp", cp, "pedsim.night.launcher.NightLauncher",
           "--headless", "--cityName=Torino", "--enableLightABTesting=true", "--abTestPairs=4000",
           "--days=1", "--jobs=1", "--stepDelayMs=0", "--exportHtmlDashboard=false", "--exportRoutes=false",
           f"--SIMULATION_START_DATE={date}", f"--seed={seed}", "--perceptionErrorSD=0",
           f"--outputTag={tag(arm, seed)}"]
    for t in TERMS:
        v, n = weights.get(t, (0, 0))
        cmd += [f"--{t}WeightVulnerable={v}", f"--{t}WeightNonVulnerable={n}"]
    with (LOGS / f"{tag(arm, seed)}.log").open("w") as h:
        return tag(arm, seed), subprocess.run(cmd, cwd=REPO, stdout=h, stderr=subprocess.STDOUT).returncode


def main():
    if sys.argv[1] == "run":
        LOGS.mkdir(exist_ok=True)
        jobs = [(a, s) for s in SEEDS for a in ARMS]
        with concurrent.futures.ThreadPoolExecutor(int(sys.argv[2]) if len(sys.argv) > 2 else 6) as pool:
            for name, code in pool.map(lambda j: execute(*j), jobs):
                print(name, code, flush=True)
    else:
        exposure = exposure_table(REPO / "src/main/resources/Torino")
        rows = [{"arm": a, "seed": s, **gap(REPO / "outputs" / tag(a, s) / "trip_diagnostic.csv", exposure)}
                for a in ARMS for s in SEEDS]
        t = pd.DataFrame(rows)
        t.to_csv("twins16.csv", index=False)
        t["same"] = 100 * t.same_route
        t["length"] = 100 * t.extra_m * t.matched / t.metres_n
        t["legs"] = 100 * (t.legs_v / t.legs_n - 1)
        t["matched_share"] = 100 * t.matched / t.legs_v
        cols = ["same", "length", "legs", "lt5_gap_pct", "lt10_gap_pct", "park_water_gap_pct", "matched_share"]
        g = t.groupby("arm", sort=False)[cols]
        mean, se = g.mean(), g.sem()
        table = mean.round(1).astype(str) + " +/- " + se.round(1).astype(str)
        print(table.to_string())


if __name__ == "__main__":
    main()
