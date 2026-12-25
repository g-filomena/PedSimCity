"""Sensitivity, calibration and validation of the cityImage route-choice models against Melbourne's
pedestrian counters.

Each run walks one shared set of origin-destination trips with one agent per route-choice scenario
(`--scenarios`), writes per-edge volumes to `outputs/PedSimCityImage/<run_id>/`, and is scored by
how well each scenario's volumes on the counter streets reproduce the counters' shares of the
weekday total. Shares and ranks, never magnitudes: the model walks a chosen number of trips while a
counter sees every pedestrian.

    python cityimage_sweep.py blocks  --sensors sensor_locations.csv --out sensor_blocks.csv
    python cityimage_sweep.py design  convergence|elements|barriers|morris|lhs|validate \
                                      [--route-lengths walkLengths] --out design.csv
    python cityimage_sweep.py run     design.csv --repo <PedSimCity checkout> --parallel 20
    python cityimage_sweep.py score   design.csv --repo ... --targets sensor_targets_2025.csv \\
                                      --link sensor_edge_link.csv --blocks sensor_blocks.csv \\
                                      --out scores.csv
    python cityimage_sweep.py morris  design.csv scores.csv --out morris.csv

**Scoring.** For each run and scenario: Spearman, Kendall's tau-b and Pearson correlation between
model and observed shares over the usable counters, the RMSE of shares, and coverage (the share of
counters the model reaches at all), over all counters and with each spatial block held out
(`block_<b>_*` scores the held-out block alone, `train_<b>_*` the rest). Counters the model never
reaches tie at zero; tau-b handles those ties, and coverage reports how many there are. Calibration
fits on the training blocks and reports the held-out one, so a parameter cannot be tuned to the
counters it is judged on.

**Route lengths.** Without `--route-lengths` the OD matrix draws each destination between
`minRouteLength` and `maxRouteLength` (900-2,700 m walked). With `--route-lengths walkLengths` every
run of the design draws its walked length from `Melbourne_walkLengths.csv` (VISTA weekday walking
stages in the City of Melbourne, `pipeline/cityimage/vista_walk_lengths.py`), and its run ID gains `_L` so
both arms can sit in one output folder.

**Controls built in.** `ROAD_DISTANCE` is the null model: least distance over the same trips, i.e.
shortest-path betweenness of the trip sample. An element earns its place only by beating it.
Scenario runs within a Morris trajectory share one seed, so the trips are identical and an
elementary effect is the parameter's, not the dice's.

Standard library, numpy and pandas only: it runs on the server where the simulations run.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd

CITY = "Melbourne"
MODE = "Testing Specific Route Choice Models"
LAUNCHER = "pedsim.cityimage.launcher.CityImageLauncher"

# One scenario per element family, each against the distance baseline; angular variants of the
# element scenarios are added by the `elements` design.
CORE_SCENARIOS = [
    "ROAD_DISTANCE",
    "ANGULAR_CHANGE",
    "REGION_DISTANCE",
    "BARRIER_DISTANCE",
    "LANDMARKS_DISTANCE",
    "LOCAL_LANDMARKS_DISTANCE",
    "DISTANT_LANDMARKS_DISTANCE",
]
ALL_SCENARIOS = CORE_SCENARIOS + [
    "LANDMARKS_ANGULAR",
    "LOCAL_LANDMARKS_ANGULAR",
    "DISTANT_LANDMARKS_ANGULAR",
    "DISTANT_LANDMARKS",
    "REGION_ANGULAR",
    "BARRIER_ANGULAR",
    "REGION_BARRIER_DISTANCE",
    "REGION_BARRIER_ANGULAR",
]

# Parameters screened by Morris: (field, low, high). Ranges span plausible values either side of
# the defaults in RouteChoicePars; they are the space searched, not claims about the city.
MORRIS_PARAMETERS = [
    ("salientNodesPercentile", 0.80, 0.97),
    ("globalLandmarkThresholdCommunity", 0.10, 0.60),
    ("localLandmarkThresholdCommunity", 0.10, 0.60),
    ("distanceNodeLandmark", 20.0, 100.0),
    ("wayfindingEasinessThresholdCommunity", 0.70, 0.99),
    ("globalLandmarknessWeightDistanceCommunity", 0.50, 1.00),
    ("regionNavActivationThreshold", 200.0, 1500.0),
    ("wayfindingEasinessThresholdRegionsCommunity", 0.60, 0.99),
    ("perceptionErrorSD", 0.00, 0.30),
    # Cost multipliers on streets along positive (parks, water) and negative (roads, railways)
    # barriers. The ends are the route-choice survey's mapping: no preference to full preference
    # is 1.0 to 0.0 for natural barriers and 1.0 to 2.0 for severing ones; 0.3 keeps a park street
    # from costing next to nothing.
    ("naturalBarrierFactor", 0.30, 1.00),
    ("severingBarrierFactor", 1.00, 2.00),
]

# What the Morris screen walks: the null, the angular minimisation, and every mechanism under both
# local heuristics, combined, so that each screened parameter acts on at least one scenario under
# each heuristic. The single-mechanism scenarios share the mechanisms and their parameters.
MORRIS_SCENARIOS = [
    "ROAD_DISTANCE",
    "ANGULAR_CHANGE",
    "LANDMARKS_DISTANCE",
    "LANDMARKS_ANGULAR",
    "REGION_BARRIER_DISTANCE",
    "REGION_BARRIER_ANGULAR",
]

# The scenarios that navigate by barriers, walked by the `barriers` design (Barrier Comparison).
BARRIER_SCENARIOS = [
    "BARRIER_DISTANCE",
    "BARRIER_ANGULAR",
    "REGION_BARRIER_DISTANCE",
    "REGION_BARRIER_ANGULAR",
]

# Counters left out of scoring, with the reason. `reliable == False` in the link (a snap over 25 m)
# is excluded as well.
EXCLUDED = {
    103: "Kensington Town Hall: outside the study area, 19 m inside the network's clipped edge",
}


# --------------------------------------------------------------------------- designs ----


def design_convergence(seeds: int) -> pd.DataFrame:
    """Trips per scenario against seed-to-seed spread: how many trips before the shares settle."""
    rows = []
    for trips in (1000, 2000, 4000, 8000):
        for seed in range(1, seeds + 1):
            rows.append(run_row(f"conv_t{trips}_s{seed}", seed, trips, CORE_SCENARIOS, {}))
    return pd.DataFrame(rows)


def design_elements(seeds: int, trips: int) -> pd.DataFrame:
    """Every scenario at default parameters, with and without floor-area-weighted trips."""
    rows = []
    for weighted in (True, False):
        for seed in range(1, seeds + 1):
            tag = "w" if weighted else "u"
            rows.append(run_row(f"elem_{tag}_s{seed}", seed, trips, ALL_SCENARIOS, {},
                                weighted=weighted))
    return pd.DataFrame(rows)


def design_barriers(seeds: int, trips: int) -> pd.DataFrame:
    """Barrier Comparison. The barrier scenarios at default parameters except for barrier perception:
    which barriers become sub-goals (positive, negative, separating; ALL is Comparison's), and, with ALL,
    which cost terms are on (neither, only the park-and-water discount, only the road-and-rail premium;
    both is Comparison's). Floor-area-weighted trips, seeds as in Comparison, so every arm is paired
    with Comparison's."""
    arms = {f"type-{t.lower()}": {"barrierType": t}
            for t in ("POSITIVE", "NEGATIVE", "SEPARATING")}
    arms["cost-none"] = {"preferenceNaturalBarriers": "false", "aversionSeveringBarriers": "false"}
    arms["cost-natural"] = {"aversionSeveringBarriers": "false"}
    arms["cost-severing"] = {"preferenceNaturalBarriers": "false"}
    rows = []
    for arm, params in arms.items():
        for seed in range(1, seeds + 1):
            rows.append(run_row(f"barr_{arm}_s{seed}", seed, trips, BARRIER_SCENARIOS, params,
                                arm=arm))
    return pd.DataFrame(rows)


def design_morris(trajectories: int, trips: int, levels: int = 4,
                  names: list[str] | None = None, scenarios: list[str] | None = None,
                  prefix: str = "morris") -> pd.DataFrame:
    """Morris one-at-a-time trajectories over `names` (all of MORRIS_PARAMETERS by default; the
    rest stay at their defaults), walking `scenarios` (MORRIS_SCENARIOS by default). The points of
    a trajectory share a seed, so their trips are identical; trajectory t uses seed t + 1."""
    screened = MORRIS_PARAMETERS if names is None else [
        (n, lo, hi) for n, (lo, hi) in parameter_bounds(names).items()]
    scenarios = MORRIS_SCENARIOS if scenarios is None else scenarios
    rng = np.random.default_rng(20260926)
    k = len(screened)
    delta = levels / (2.0 * (levels - 1))
    grid = np.arange(levels) / (levels - 1)
    rows = []
    for t in range(trajectories):
        start = rng.choice(grid[grid <= 1.0 - delta + 1e-9], size=k)
        order = rng.permutation(k)
        signs = rng.choice([-1.0, 1.0], size=k)
        point = start.copy()
        # A step goes up by delta unless that would leave [0, 1].
        points = [point.copy()]
        changed = [None]
        for j in order:
            step = delta if (signs[j] > 0 and point[j] + delta <= 1.0 + 1e-9) or point[j] - delta < -1e-9 else -delta
            point[j] = point[j] + step
            points.append(point.copy())
            changed.append(j)
        for i, (x, j) in enumerate(zip(points, changed)):
            params = {name: round(low + xi * (high - low), 4)
                      for (name, low, high), xi in zip(screened, x)}
            rows.append(run_row(f"{prefix}_t{t}_p{i}", t + 1, trips, scenarios, params,
                                trajectory=t, point=i,
                                changed="" if j is None else screened[j][0]))
    return pd.DataFrame(rows)


def parameter_bounds(names: list[str]) -> dict[str, tuple[float, float]]:
    bounds = {n: (lo, hi) for n, lo, hi in MORRIS_PARAMETERS}
    unknown = [n for n in names if n not in bounds]
    if unknown:
        raise SystemExit(f"not a screened parameter: {', '.join(unknown)}")
    return {n: bounds[n] for n in names}


def design_lhs(scenario: str, names: list[str], points: int, seeds: int,
               trips: int) -> pd.DataFrame:
    """Latin hypercube over `names` (ranges as in MORRIS_PARAMETERS) for one scenario. Replicate r
    uses seed 100 + r at every point, so the trips are common across points and the surface an
    emulator fits is the parameters', not the trips'."""
    bounds = parameter_bounds(names)
    rng = np.random.default_rng(20261118)
    unit = (rng.permuted(np.tile(np.arange(points), (len(names), 1)), axis=1).T
            + rng.random((points, len(names)))) / points
    rows = []
    for i, x in enumerate(unit):
        params = {n: round(lo + xi * (hi - lo), 4) for (n, (lo, hi)), xi in zip(bounds.items(), x)}
        for r in range(1, seeds + 1):
            rows.append(run_row(f"lhs_{scenario}_p{i}_s{r}", 100 + r, trips, [scenario], params,
                                point=i))
    return pd.DataFrame(rows)


def design_validate(calibrated: dict, seeds: int, fold_seeds: int, trips: int) -> pd.DataFrame:
    """Validation. Defaults for the calibrated models and the null in one run per seed; each model at the
    point calibrated on all blocks; and each model at each fold's point, for the held-out block
    that fold never saw. Seeds 201 onwards, used by no earlier stage."""
    models = list(calibrated)
    rows = []
    for s in range(seeds):
        rows.append(run_row(f"val_default_s{s}", 201 + s, trips, models + ["ROAD_DISTANCE"], {},
                            arm="default"))
        for m in models:
            rows.append(run_row(f"val_{m}_all_s{s}", 201 + s, trips, [m], calibrated[m]["all"],
                                arm="calibrated", fold="all"))
    for m in models:
        for fold, params in calibrated[m].items():
            if fold == "all":
                continue
            for s in range(fold_seeds):
                rows.append(run_row(f"val_{m}_f{fold}_s{s}", 201 + s, trips, [m], params,
                                    arm="fold", fold=fold))
    return pd.DataFrame(rows)


def run_row(run_id, seed, trips, scenarios, params, weighted=True, **extra):
    return {"run_id": run_id, "seed": seed, "trips": trips, "scenarios": ",".join(scenarios),
            "weighted": weighted, "params": json.dumps(params, sort_keys=True), **extra}


# ------------------------------------------------------------------------------ runs ----


def command(row, repo: Path, heap: str) -> list[str]:
    java = os.environ.get("JAVA", "java")
    cp = f"{repo / 'target' / 'classes'}{os.pathsep}{(repo / 'cp.txt').read_text().strip()}"
    args = [java, f"-Xmx{heap}", "-cp", cp, LAUNCHER, "--headless", f"--cityName={CITY}",
            f"--stringMode={MODE}", f"--scenarios={row.scenarios}",
            f"--numberTripsPerAgent={int(row.trips)}", "--jobs=1", f"--seed={int(row.seed)}",
            f"--weightODByFloorArea={str(bool(row.weighted)).lower()}",
            f"--outputTag={row.run_id}", "--stepDelayMs=0", "--exportHtmlDashboard=false"]
    lengths = getattr(row, "route_lengths", "")
    if isinstance(lengths, str) and lengths:
        args.append(f"--routeLengths={lengths}")
    for key, value in json.loads(row.params).items():
        args.append(f"--{key}={value}")
    return args


def volumes_path(repo: Path, run_id: str) -> Path | None:
    """The run's street volumes: ``<repo>/data/<run_id>.csv`` in an experiment folder on gdsl1
    (``~/runs/PedSimCityImage/<date>_melbourne-<stage>``), else the newest file the model wrote."""
    flat = repo / "data" / f"{run_id}.csv"
    if flat.exists():
        return flat
    folder = repo / "outputs" / "PedSimCityImage" / run_id / "streetVolumes"
    files = sorted(folder.glob("*.csv")) if folder.is_dir() else []
    return files[-1] if files else None


def execute(row, repo: Path, heap: str) -> tuple[str, int]:
    if volumes_path(repo, row.run_id) is not None:
        return row.run_id, 0
    log = repo / "outputs" / "sweep_logs"
    log.mkdir(parents=True, exist_ok=True)
    with (log / f"{row.run_id}.log").open("w") as handle:
        code = subprocess.run(command(row, repo, heap), cwd=repo, stdout=handle,
                              stderr=subprocess.STDOUT).returncode
    return row.run_id, code


def run_design(design: pd.DataFrame, repo: Path, parallel: int, heap: str) -> None:
    rows = list(design.itertuples(index=False))
    with concurrent.futures.ThreadPoolExecutor(max_workers=parallel) as pool:
        for n, (run_id, code) in enumerate(
                pool.map(lambda r: execute(r, repo, heap), rows), start=1):
            print(f"[{n}/{len(rows)}] {run_id}: {'ok' if code == 0 else f'exit {code}'}",
                  flush=True)


# --------------------------------------------------------------------------- scoring ----


def usable_counters(targets: pd.DataFrame, link: pd.DataFrame, blocks: pd.DataFrame,
                    daytype: str = "weekday", hours: str = "7-19") -> pd.DataFrame:
    """Counters with a target in the chosen day type and time window, a reliable snap, and no
    listed exclusion. 07-19 on weekdays by default: the daytime pattern a model without a clock
    implicitly represents."""
    t = targets[(targets.daytype == daytype) & (targets.hours == hours)][["location_id", "share"]]
    if t.location_id.duplicated().any():
        raise SystemExit(f"more than one target per counter for {daytype} {hours}")
    lk = link[["location_id", "edgeID", "reliable"]]
    table = t.merge(lk, on="location_id").merge(blocks, on="location_id")
    table = table[table.reliable.astype(str).str.lower().eq("true")]
    table = table[~table.location_id.isin(EXCLUDED)]
    return table.reset_index(drop=True)


def kendall_tau_b(x, y) -> float:
    """Kendall's tau-b: concordant minus discordant pairs over the pairs untied in each variable.
    pandas' own Kendall needs scipy, which the server lacks."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    iu = np.triu_indices(len(x), k=1)
    dx = np.sign(np.subtract.outer(x, x))[iu]
    dy = np.sign(np.subtract.outer(y, y))[iu]
    denominator = np.sqrt(np.abs(dx).sum() * np.abs(dy).sum())
    return float((dx * dy).sum() / denominator) if denominator > 0 else np.nan


def metrics(model: pd.Series, observed: pd.Series) -> dict:
    """Spearman ranks ties at their average, which is correct but lets the counters the model never
    reaches (all tied at zero) flatten the bottom of the ranking. Kendall's tau-b counts tied pairs
    as neither agreeing nor disagreeing, and coverage says how many counters the model reached."""
    if model.sum() <= 0 or len(model) < 5:
        return {"spearman": np.nan, "kendall": np.nan, "pearson": np.nan, "rmse": np.nan,
                "coverage": np.nan}
    m, o = model / model.sum(), observed / observed.sum()
    return {"spearman": m.rank().corr(o.rank()), "kendall": kendall_tau_b(m, o),
            "pearson": m.corr(o), "rmse": float(np.sqrt(((m - o) ** 2).mean())),
            "coverage": float((m > 0).mean())}


def score_run(row, repo: Path, counters: pd.DataFrame) -> list[dict]:
    path = volumes_path(repo, row.run_id)
    if path is None:
        return []
    volumes = pd.read_csv(path)
    merged = counters.merge(volumes, on="edgeID", how="left").fillna(0)
    out = []
    for scenario in row.scenarios.split(","):
        if scenario not in merged or merged[scenario].sum() == 0:
            continue
        record = {"run_id": row.run_id, "scenario": scenario, "counters": len(merged),
                  "zero_counters": int((merged[scenario] == 0).sum())}
        for key, value in metrics(merged[scenario], merged.share).items():
            record[f"all_{key}"] = value
        for block in sorted(merged.block.unique()):
            held = merged[merged.block == block]
            train = merged[merged.block != block]
            for part, rows in (("block", held), ("train", train)):
                scores = metrics(rows[scenario], rows.share)
                for key in ("spearman", "kendall", "coverage"):
                    record[f"{part}_{block}_{key}"] = scores[key]
        out.append(record)
    return out


# -------------------------------------------------------------------------- analysis ----


def morris_effects(design: pd.DataFrame, scores: pd.DataFrame, metric: str) -> pd.DataFrame:
    """Elementary effects of each parameter on `metric`, per scenario: mu* and sigma."""
    merged = scores.merge(design, on="run_id")
    changed = set(design["changed"].dropna())
    names = [p[0] for p in MORRIS_PARAMETERS if p[0] in changed]
    rows = []
    for scenario, g in merged.groupby("scenario"):
        effects = {n: [] for n in names}
        for _, traj in g.sort_values("point").groupby("trajectory"):
            traj = traj.reset_index(drop=True)
            for i in range(1, len(traj)):
                name = traj.loc[i, "changed"]
                before = json.loads(traj.loc[i - 1, "params"])[name]
                after = json.loads(traj.loc[i, "params"])[name]
                low, high = next((lo, hi) for n, lo, hi in MORRIS_PARAMETERS if n == name)
                step = (after - before) / (high - low)
                if step != 0:
                    effects[name].append((traj.loc[i, metric] - traj.loc[i - 1, metric]) / step)
        for name, values in effects.items():
            v = np.array(values, dtype=float)
            v = v[~np.isnan(v)]
            rows.append({"scenario": scenario, "parameter": name, "n": len(v),
                         "mu_star": np.abs(v).mean() if len(v) else np.nan,
                         "mu": v.mean() if len(v) else np.nan,
                         "sigma": v.std(ddof=1) if len(v) > 1 else np.nan})
    return pd.DataFrame(rows).sort_values(["scenario", "mu_star"], ascending=[True, False])


def make_blocks(sensors_csv: Path, splits: int = 2) -> pd.DataFrame:
    """Spatial blocks of counters of near-equal size, for held-out validation: the counters are
    split at the median of the wider axis, and each half again, `splits` times, giving 2**splits
    blocks. Clustering would follow the counters into the CBD and leave blocks of a handful."""
    s = pd.read_csv(sensors_csv, sep=";", encoding="utf-8-sig")
    lat0 = np.radians(s.latitude.mean())
    s["x"] = s.longitude * 111320 * np.cos(lat0)
    s["y"] = s.latitude * 110574
    groups = [s.index.to_numpy()]
    for _ in range(splits):
        halves = []
        for idx in groups:
            part = s.loc[idx]
            axis = "x" if np.ptp(part.x) >= np.ptp(part.y) else "y"
            ordered = part.sort_values([axis, "location_id"]).index.to_numpy()
            halves.extend([ordered[: len(ordered) // 2], ordered[len(ordered) // 2:]])
        groups = halves
    block = pd.Series(0, index=s.index)
    for b, idx in enumerate(groups):
        block.loc[idx] = b
    return pd.DataFrame({"location_id": s.location_id, "block": block.values})


# ------------------------------------------------------------------------------- cli ----


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("blocks")
    b.add_argument("--sensors", type=Path, required=True)
    b.add_argument("--splits", type=int, default=2)
    b.add_argument("--out", type=Path, required=True)
    d = sub.add_parser("design")
    d.add_argument("kind",
                   choices=["convergence", "elements", "barriers", "morris", "lhs", "validate"])
    d.add_argument("--route-lengths", default="",
                   help="layer of observed walked route lengths, e.g. walkLengths")
    d.add_argument("--seeds", type=int, default=4)
    d.add_argument("--trips", type=int, default=1000)
    d.add_argument("--trajectories", type=int, default=10)
    d.add_argument("--scenario", help="lhs: the one scenario the hypercube is for")
    d.add_argument("--parameters",
                   help="lhs, morris: comma-separated parameters (morris: all by default)")
    d.add_argument("--scenarios", help="morris: comma-separated scenarios (MORRIS_SCENARIOS)")
    d.add_argument("--prefix", default="morris", help="morris: run ID prefix")
    d.add_argument("--points", type=int, default=100)
    d.add_argument("--calibrated", type=Path, help="validate: calibrated.json")
    d.add_argument("--fold-seeds", type=int, default=5)
    d.add_argument("--out", type=Path, required=True)
    r = sub.add_parser("run")
    r.add_argument("design", type=Path)
    r.add_argument("--repo", type=Path, required=True)
    r.add_argument("--parallel", type=int, default=8)
    r.add_argument("--heap", default="8g")
    s = sub.add_parser("score")
    s.add_argument("design", type=Path)
    s.add_argument("--repo", type=Path, required=True)
    s.add_argument("--targets", type=Path, required=True)
    s.add_argument("--link", type=Path, required=True)
    s.add_argument("--blocks", type=Path, required=True)
    s.add_argument("--out", type=Path, required=True)
    s.add_argument("--daytype", default="weekday")
    s.add_argument("--hours", default="7-19")
    m = sub.add_parser("morris")
    m.add_argument("design", type=Path)
    m.add_argument("scores", type=Path)
    m.add_argument("--metric", default="all_kendall")
    m.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)

    if args.cmd == "blocks":
        blocks = make_blocks(args.sensors, args.splits)
        blocks.to_csv(args.out, index=False)
        print(blocks.block.value_counts().sort_index().to_string())
    elif args.cmd == "design":
        design = {"convergence": lambda: design_convergence(args.seeds),
                  "elements": lambda: design_elements(args.seeds, args.trips),
                  "barriers": lambda: design_barriers(args.seeds, args.trips),
                  "morris": lambda: design_morris(
                      args.trajectories, args.trips,
                      names=args.parameters.split(",") if args.parameters else None,
                      scenarios=args.scenarios.split(",") if args.scenarios else None,
                      prefix=args.prefix),
                  "lhs": lambda: design_lhs(args.scenario, args.parameters.split(","),
                                            args.points, args.seeds, args.trips),
                  "validate": lambda: design_validate(json.loads(args.calibrated.read_text()),
                                                      args.seeds, args.fold_seeds, args.trips),
                  }[args.kind]()
        design["route_lengths"] = args.route_lengths
        if args.route_lengths:
            design["run_id"] = design.run_id + "_L"
        design.to_csv(args.out, index=False)
        print(f"{len(design)} runs -> {args.out}")
    elif args.cmd == "run":
        run_design(pd.read_csv(args.design), args.repo, args.parallel, args.heap)
    elif args.cmd == "score":
        counters = usable_counters(pd.read_csv(args.targets), pd.read_csv(args.link),
                                   pd.read_csv(args.blocks), args.daytype, args.hours)
        print(f"{len(counters)} counters scored; excluded: "
              + "; ".join(f"{k} ({v.split(':')[0]})" for k, v in EXCLUDED.items()))
        records = []
        for row in pd.read_csv(args.design).itertuples(index=False):
            records.extend(score_run(row, args.repo, counters))
        scores = pd.DataFrame(records)
        scores.to_csv(args.out, index=False)
        print(f"{len(scores)} run-scenario scores -> {args.out}")
    elif args.cmd == "morris":
        effects = morris_effects(pd.read_csv(args.design), pd.read_csv(args.scores), args.metric)
        effects.to_csv(args.out, index=False)
        print(effects.to_string(index=False))


if __name__ == "__main__":
    sys.exit(main())
