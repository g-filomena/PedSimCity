"""Everything the results site takes from one set of night runs, written into one folder.

    python3 site_bundle.py --design design.csv --arm default --runs <stage folder> \
        --stage Validation [--twins twins.csv] [--provenance PROVENANCE] [--streets streets.csv] \
        --out <folder>

The design is the stage's own list of runs (``run_id, season, day, date, seed, share, ..., arm``);
the rows of ``--arm`` are the runs published. ``--runs`` is either a stage's ``data/`` folder on
gdsl1 (``~/runs/Night/<date>_paper-validation/data``: ``<run_id>_streets.csv``, ``<run_id>_day.csv``
and ``<run_id>_trips.csv`` per run, each run one job of one day) or a model's outputs folder, where
``PedSimCityNight/<run_id>/`` holds ``streetVolumes/`` and ``daySummary/`` and ``<run_id>/`` the
``trip_diagnostic*.csv``. Writes:

    seasons/<season>.json        street volumes of the season's mean day, seeds pooled
    seasons/trips_summary.json   legs, metres and lux by population, per season
    twins.json                   each twin arm: mean and standard error over seeds
    streets.csv                  every street's night terms (NightCostTermRoutes --streets), if given
    design.csv                   the design, as read
    source.json                  which runs, which code, which files, when

A season's mean day weighs each weekday run 5 and each Sunday run 2 (``DAY_WEIGHT``), so counts
stay whole numbers and ``dayJobs`` (the sum of the weights) divides them back to one day.

Standard library only: it runs on gdsl1, where the runs are.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
import sys
import tempfile
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from aggregate_season_volumes import aggregate, read_day_summary  # noqa: E402
from summarise_season_trips import summarise  # noqa: E402

DAY_WEIGHT = {"wed": 5, "sun": 2}  # the mean day of a week: five weekdays to two Sundays
MODULE = "PedSimCityNight"


def run_folders(runs: Path, run_id: str, scratch: Path) -> tuple[Path, Path]:
    """The run's volume folder (``streetVolumes/``, ``daySummary/``) and its trips folder. A run kept
    as files in a stage's ``data/`` is shown through links in ``scratch``, laid out as the model
    writes them, as job 0 of day 1."""
    streets = runs / f"{run_id}_streets.csv"
    if not streets.exists():
        return runs / MODULE / run_id, runs / run_id
    view = scratch / run_id
    for target, link in ((streets, view / "streetVolumes" / "0_0_1.csv"),
                         (runs / f"{run_id}_day.csv", view / "daySummary" / "0_0.csv"),
                         (runs / f"{run_id}_trips.csv", view / "trips" / "trip_diagnostic.csv")):
        link.parent.mkdir(parents=True, exist_ok=True)
        link.symlink_to(target.resolve())
    return view, view / "trips"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def design_rows(design: Path, arm: str) -> list[dict[str, str]]:
    with design.open(newline="") as handle:
        rows = [r for r in csv.DictReader(handle) if r.get("arm", "") == arm]
    if not rows:
        sys.exit(f"{design}: no run of arm {arm!r}")
    unknown = sorted({r["day"] for r in rows} - set(DAY_WEIGHT))
    if unknown:
        sys.exit(f"{design}: no weight for day {', '.join(unknown)}")
    return rows


def mean_se(values: list[float]) -> dict:
    n = len(values)
    mean = sum(values) / n
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1)) if n > 1 else 0.0
    return {"mean": mean, "se": sd / math.sqrt(n)}


def twin_arms(path: Path) -> dict:
    """Per arm, over seeds: the vulnerable twin against the other, in percent."""
    by_arm: dict[str, list[dict[str, str]]] = defaultdict(list)
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            by_arm[row["arm"]].append(row)
    arms = {}
    for arm, rows in by_arm.items():
        def column(fn):
            return mean_se([fn({k: float(v) for k, v in r.items() if k != "arm"}) for r in rows])
        arms[arm] = {
            "seeds": len(rows),
            "legs": column(lambda r: 100 * (r["legs_v"] / r["legs_n"] - 1)),
            "matched": column(lambda r: 100 * r["matched"] / r["legs_v"]),
            "sameRoute": column(lambda r: 100 * r["same_route"]),
            "below5": column(lambda r: r["lt5_gap_pct"]),
            "below10": column(lambda r: r["lt10_gap_pct"]),
            "parkWater": column(lambda r: r["park_water_gap_pct"]),
        }
    return arms


def provenance_lines(path: Path) -> dict:
    """``key value`` lines of a stage's PROVENANCE file (commit, date, java); the rest as text."""
    keys, rest = {}, []
    for line in path.read_text().splitlines():
        head, _, tail = line.partition(" ")
        if head in ("commit", "date", "java"):
            keys[head] = tail.strip()
        elif line.strip():
            rest.append(line.strip())
    return {**keys, "files": rest}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--design", type=Path, required=True)
    parser.add_argument("--arm", required=True)
    parser.add_argument("--runs", type=Path, required=True, help="the stage's folder of runs")
    parser.add_argument("--stage", required=True, help="the stage's name, e.g. Validation")
    parser.add_argument("--twins", type=Path, help="per-seed twin gaps (night_twins.py gap)")
    parser.add_argument("--provenance", type=Path, help="the stage's PROVENANCE file")
    parser.add_argument("--streets", type=Path, help="every street's night terms, from the runs' code")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    rows = design_rows(args.design, args.arm)
    if args.out.exists():
        shutil.rmtree(args.out)
    (args.out / "seasons").mkdir(parents=True)
    shutil.copy2(args.design, args.out / "design.csv")

    by_season: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        by_season[row["season"]].append(row)

    trips = {}
    scratch = Path(tempfile.mkdtemp(prefix="site_bundle_"))
    for season, season_rows in sorted(by_season.items()):
        folders = [run_folders(args.runs, r["run_id"], scratch) for r in season_rows]
        dirs = [volumes for volumes, _ in folders]
        weights = [DAY_WEIGHT[r["day"]] for r in season_rows]
        missing = [str(d) for d in dirs if not (d / "streetVolumes").is_dir()]
        if missing:
            sys.exit("runs missing:\n  " + "\n  ".join(missing))
        result = aggregate(dirs, None, weights)
        summary = read_day_summary(dirs, None, weights)
        result["season"] = season
        result["dates"] = sorted({r["date"] for r in season_rows})
        result["daySummary"] = summary
        (args.out / "seasons" / f"{season}.json").write_text(json.dumps(result, separators=(",", ":")))
        trips[season] = summarise([trip_dir for _, trip_dir in folders], None, weights)
        print(f"{season}: {len(dirs)} runs, {result['dayJobs']} weighted day-jobs, "
              f"{len(result['edges'])} edges with flow, {trips[season]['legs']} weighted legs", flush=True)
    (args.out / "seasons" / "trips_summary.json").write_text(json.dumps(trips, separators=(",", ":")))
    shutil.rmtree(scratch)

    source = {
        "stage": args.stage,
        "arm": args.arm,
        "generated": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "design": {"path": str(args.design), "sha256": sha256(args.design)},
        "runsFolder": str(args.runs),
        "dayWeight": DAY_WEIGHT,
        "share": sorted({float(r["share"]) for r in rows if r.get("share")}),
        "seeds": sorted({r["seed"] for r in rows}),
        "runs": [{k: r[k] for k in ("run_id", "season", "day", "date", "seed")} for r in rows],
    }
    if args.provenance:
        source["code"] = provenance_lines(args.provenance)
    if args.twins:
        twins = {"path": str(args.twins), "sha256": sha256(args.twins), "arms": twin_arms(args.twins)}
        (args.out / "twins.json").write_text(json.dumps(twins, indent=1))
        source["twins"] = {"path": twins["path"], "sha256": twins["sha256"]}
    if args.streets:
        shutil.copy2(args.streets, args.out / "streets.csv")
        source["streets"] = {"path": str(args.streets), "sha256": sha256(args.streets)}
    (args.out / "source.json").write_text(json.dumps(source, indent=1))
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
