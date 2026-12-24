"""Whether the model ranks Cuebiq's tiles better than where people live and work: a partial measure C.

Measure C of night_score.py ranks, hour by hour, the geohash6 tiles by the model's walked metres
and by Cuebiq's mean daily devices with a ping under 8 km/h. That filter keeps phones that do not
move, and a static map of residents reaches rho 0.94 at night (night_cuebiq_baseline.py). Here
the ranks of Cuebiq and of the model are each regressed, per hour, on the ranks of census residents
and ISTAT employees per tile, and the two residuals are correlated: a partial Spearman's rho, the
part of the model's agreement that the two maps do not already give. The street length per tile
goes through the same partial, as the reference the model has to beat.

    python night_cuebiq_partial.py geometry.pkl --runs <outputs/PedSimCityNight> --sets sets.csv \\
        --tiles geohash6_tiles.gpkg --census Torino_censusData.gpkg --employment Torino_employment.gpkg \\
        [--scores results/validation/scores.csv] --out <new directory>

Writes ``hourly.csv`` (plain and partial rho by set and hour), ``sets.csv`` (day and night means
by set), ``summary.csv`` (mean and seed SD by season and arm, with the street row) and
``reference.csv`` (the street map's plain and partial rho by season and hour). With --scores, the
plain day and night means must reproduce the scored C to 1e-9.
"""

from __future__ import annotations

import argparse
import pickle
import sys
from pathlib import Path

import geopandas as gpd
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import night_score  # noqa: E402
from night_cuebiq_baseline import DAY_HOURS, NIGHT_HOURS, by_area  # noqa: E402


def residual(y: np.ndarray, controls: np.ndarray) -> np.ndarray:
    design = np.column_stack([np.ones(len(y)), controls])
    beta, *_ = np.linalg.lstsq(design, y, rcond=None)
    return y - design @ beta


def partial(x: pd.Series, y: pd.Series, controls: pd.DataFrame) -> tuple[float, float]:
    """Plain and partial Spearman's rho of x and y, over the tiles where y is known."""
    ok = y.notna()
    rx, ry = x[ok].rank().to_numpy(), y[ok].rank().to_numpy()
    rc = controls[ok].rank().to_numpy()
    plain = float(np.corrcoef(rx, ry)[0, 1])
    return plain, float(np.corrcoef(residual(rx, rc), residual(ry, rc))[0, 1])


def sim_tiles(geo: dict, volume: pd.DataFrame, index: pd.Index) -> pd.DataFrame:
    """Metres walked per tile and hour, as night_score.score_set computes them for C."""
    hourly = volume.assign(total=volume.vuln_count + volume.norm_count)
    tp = geo["tile_pieces"].merge(hourly[["edgeID", "hour", "total"]], on="edgeID")
    tp["metres"] = tp.total * tp.m
    return tp.pivot_table(index="geohash6", columns="hour", values="metres", aggfunc="sum",
                          fill_value=0.0).reindex(index=index, columns=range(24), fill_value=0.0)


def means(frame: pd.DataFrame, keys: list[str]) -> pd.DataFrame:
    out = []
    for key, group in frame.groupby(keys):
        row = dict(zip(keys, key if isinstance(key, tuple) else (key,)))
        for col in ("rho", "rho_partial"):
            r = group.set_index("hour")[col]
            row[f"{col}_day"] = float(np.nanmean(r[DAY_HOURS]))
            row[f"{col}_night"] = float(np.nanmean(r[NIGHT_HOURS]))
        out.append(row)
    return pd.DataFrame(out)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("geometry", type=Path)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--sets", type=Path, required=True)
    parser.add_argument("--tiles", type=Path, required=True)
    parser.add_argument("--census", type=Path, required=True)
    parser.add_argument("--employment", type=Path, required=True)
    parser.add_argument("--scores", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True)

    with open(args.geometry, "rb") as handle:
        geo = pickle.load(handle)
    tiles = gpd.read_file(args.tiles)[["geohash6", "geometry"]].to_crs(3003)
    maps = pd.DataFrame({"residents": by_area(tiles, gpd.read_file(args.census), "residents"),
                         "employees": by_area(tiles, gpd.read_file(args.employment), "employees")}
                        ).fillna(0.0)
    street = geo["tile_pieces"].groupby("geohash6").m.sum()

    reference = []
    for season, cq in sorted(geo["cuebiq"].items()):
        controls = maps.reindex(cq.index, fill_value=0.0)
        s = street.reindex(cq.index, fill_value=0.0)
        for hour in range(24):
            plain, part = partial(s, cq[hour], controls)
            reference.append({"season": season, "hour": hour, "rho": plain, "rho_partial": part})
    reference = pd.DataFrame(reference)
    reference.to_csv(args.out / "reference.csv", index=False)

    design = pd.read_csv(args.sets, dtype={"sun": str}).fillna({"sun": ""})
    rows = []
    for row in design.itertuples(index=False):
        if row.season not in geo["cuebiq"]:
            continue
        cq = geo["cuebiq"][row.season]
        controls = maps.reindex(cq.index, fill_value=0.0)
        sim = sim_tiles(geo, night_score.month_volume(args.runs, row.wed, row.sun or None), cq.index)
        for hour in range(24):
            plain, part = partial(sim[hour], cq[hour], controls)
            rows.append({"set_id": row.set_id, "season": row.season, "arm": row.arm, "hour": hour,
                         "rho": plain, "rho_partial": part})
        print(f"{row.set_id}: done", flush=True)
    hourly = pd.DataFrame(rows)
    hourly.to_csv(args.out / "hourly.csv", index=False)
    sets = means(hourly, ["set_id", "season", "arm"])
    sets.to_csv(args.out / "sets.csv", index=False)

    if args.scores:
        scored = pd.read_csv(args.scores).set_index("set_id")
        mine = sets.set_index("set_id")
        gap = max(np.nanmax(np.abs(mine.rho_day - scored.cuebiq_rho_day.reindex(mine.index))),
                  np.nanmax(np.abs(mine.rho_night - scored.cuebiq_rho_night.reindex(mine.index))))
        print(f"plain rho against {args.scores.name}: largest difference {gap:.2e}")
        if not gap < 1e-9:
            raise SystemExit("the plain rho does not reproduce the scored C")

    columns = ["rho_day", "rho_night", "rho_partial_day", "rho_partial_night"]
    grouped = sets.groupby(["season", "arm"])[columns]
    summary = grouped.mean().join(grouped.std().add_suffix("_sd")).reset_index()
    street_rows = means(reference, ["season"]).assign(arm="street length")
    summary = pd.concat([summary, street_rows], ignore_index=True)
    summary.to_csv(args.out / "summary.csv", index=False)
    print(summary[["season", "arm"] + columns].round(3).to_string(index=False))


if __name__ == "__main__":
    main()
