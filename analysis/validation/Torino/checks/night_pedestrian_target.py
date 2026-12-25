"""Scores the Validation runs against pedestrian estimates of Vodafone passing presence, as a check on the target.

Vodafone's passing presence counts every mode. torino_vodafone/pedestrians_roads.py (observed-data
repository) removes from it the metro, rail and tram alignments and car-only roads (``ped_high``), also
the car-only rate on primary and secondary roads (``ped_mid``), or every road term (``ped_low``). Each
estimate replaces the observed total, ``passing_<band>``, of the scoring geometry; the runs, the sets and
night_score.py are unchanged. ``passing`` is the unchanged geometry and must reproduce the given scores.

A target is ``name=column``, or ``name=column:women:men`` when the estimates also give the presence of
women and men; those replace ``passF_<band>`` and ``passM_<band>``, so the women's change and the cell rho by sex
are scored on them. Without them, those measures remain those of the raw presence. The arterial-traffic
estimate (torino_vodafone/pedestrians_5t.py) gives both, at two assumed shares of women in vehicles:

    --target ped_5t_w35=ped_5t:ped_5t_F_35:ped_5t_M_35 --target ped_5t_w50=ped_5t:ped_5t_F_50:ped_5t_M_50

    python night_pedestrian_target.py geometry.pkl --estimates torino_pedestrians_roads_long.csv \\
        --runs <outputs/PedSimCityNight> --sets sets.csv --reference results/validation/scores.csv \\
        --seed-sd results/calibration/scores_seed.csv --out <new directory>

Writes, under --out, ``<target>/scores.csv``, the validation rule per target (``<target>/rule/``,
``<target>/rule.txt``), ``baseline_<target>.csv`` (walking in proportion to street length) and
``targets.csv``, the mean and seed standard deviation of each measure by target, season and arm.
"""

from __future__ import annotations

import argparse
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import night_score  # noqa: E402

TARGETS = ["ped_high=ped_high", "ped_mid=ped_mid", "ped_low=ped_low"]
MEASURES = ["rho_total_day", "rho_total_night", "mis_day", "mis_night", "rho_diurnal",
            "centre_ratio_day_sim", "centre_ratio_day_obs",
            "centre_ratio_night_sim", "centre_ratio_night_obs"]
TORINO = Path(__file__).resolve().parents[1]


def parse(spec: str) -> tuple[str, list[str]]:
    """``name=column[:women:men]`` -> name, columns."""
    name, _, columns = spec.partition("=")
    columns = columns.split(":")
    if not name or len(columns) not in (1, 3):
        raise SystemExit(f"--target {spec}: expected name=column or name=column:women:men")
    return name, columns


def replaced(geo: dict, estimates: pd.DataFrame, columns: list[str]) -> dict:
    """The geometry with the observed totals, and by sex if given, taken from the estimates."""
    observed = {}
    for season, table in geo["obs"].items():
        table = table.copy()
        mine = estimates[estimates.season == season]
        for band in night_score.BAND_KEYS:
            rows = mine[mine.band == band].set_index("quadkey").reindex(table.index)
            raw = table[f"passing_{band}"].to_numpy(float)
            if not np.allclose(rows.passing.to_numpy(float), raw, atol=0.051, equal_nan=True):
                raise SystemExit(f"{season} {band}: the estimates were not made from this presence data")
            table[f"passing_{band}"] = rows[columns[0]].to_numpy(float)
            if len(columns) == 3:
                for sex, column in (("passF", columns[1]), ("passM", columns[2])):
                    if not np.allclose(rows[sex].to_numpy(float), table[f"{sex}_{band}"].to_numpy(float),
                                       atol=0.051, equal_nan=True):
                        raise SystemExit(f"{season} {band}: {sex} was not made from this presence data")
                    table[f"{sex}_{band}"] = rows[column].to_numpy(float)
        observed[season] = table
    return {**geo, "obs": observed}


def zeroed(geo: dict, estimates: pd.DataFrame, targets: list[tuple[str, list[str]]]) -> None:
    """How much of the presence on cells with street each estimate keeps."""
    cells = geo["street_m"][geo["street_m"] > 0].index
    mine = estimates[estimates.quadkey.isin(cells)]
    for target, columns in targets[1:]:
        kept = mine[columns[0]]
        emptied = ((mine.passing > 0) & (kept == 0)).mean()
        print(f"{target}: keeps {kept.sum() / mine.passing.sum():.1%} of presence, "
              f"{emptied:.1%} of cell-band values with presence fall to zero")


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("geometry", type=Path)
    parser.add_argument("--estimates", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--sets", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--seed-sd", type=Path, required=True)
    parser.add_argument("--target", action="append", metavar="NAME=COLUMN[:WOMEN:MEN]",
                        help="repeatable; default " + " ".join(TARGETS) + ". The raw presence, "
                        "passing, is always scored first, as the control")
    parser.add_argument("--rule", type=Path, default=TORINO / "night_validation_rule.py")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True)

    with open(args.geometry, "rb") as handle:
        geo = pickle.load(handle)
    estimates = pd.read_csv(args.estimates, dtype={"quadkey": str})
    targets = [parse(spec) for spec in ["passing=passing"] + (args.target or TARGETS)]
    zeroed(geo, estimates, targets)

    tables = []
    for target, columns in targets:
        folder = args.out / target
        folder.mkdir()
        geometry = folder / "geometry.pkl"
        with open(geometry, "wb") as handle:
            pickle.dump(geo if target == "passing" else replaced(geo, estimates, columns), handle)
        night_score.score(geometry, args.runs, args.sets, folder / "scores.csv")
        night_score.baseline(geometry, args.out / f"baseline_{target}.csv")
        geometry.unlink()
        scores = pd.read_csv(folder / "scores.csv")
        expected = len(pd.read_csv(args.sets))
        if len(scores) != expected:
            raise SystemExit(f"{target}: {len(scores)} of {expected} sets scored")

        if target == "passing":
            reference = pd.read_csv(args.reference).set_index("set_id")
            mine = scores.set_index("set_id").reindex(reference.index)
            columns = [c for c in reference.select_dtypes("number").columns if c in mine.columns]
            gap = np.nanmax(np.abs(mine[columns].to_numpy(float) - reference[columns].to_numpy(float)))
            print(f"control against {args.reference.name}: {len(reference)} sets, {len(columns)} columns, "
                  f"largest difference {gap:.2e}")
            if not gap < 1e-9:
                raise SystemExit("the unchanged geometry does not reproduce the reference scores")

        ruled = subprocess.run([sys.executable, str(args.rule), str(folder / "scores.csv"),
                                "--seed-sd", str(args.seed_sd), "--out", str(folder / "rule")],
                               capture_output=True, text=True, check=True)
        (folder / "rule.txt").write_text(ruled.stdout)
        print(f"{target}: {ruled.stdout.strip().splitlines()[-1]}", flush=True)

        grouped = scores.groupby(["season", "arm"])[MEASURES]
        table = grouped.mean().join(grouped.std().add_suffix("_sd")).reset_index()
        tables.append(table.assign(target=target))

    pd.concat(tables).to_csv(args.out / "targets.csv", index=False)
    print(f"-> {args.out / 'targets.csv'}")


if __name__ == "__main__":
    main()
