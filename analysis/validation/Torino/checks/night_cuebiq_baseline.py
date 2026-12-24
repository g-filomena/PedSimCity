"""What a model without agents scores against Cuebiq: the reference for measure C of night_score.py.

C ranks, hour by hour, the geohash6 tiles by the model's walked metres and by Cuebiq's mean daily
devices with a ping under 8 km/h. That filter keeps phones that do not move, so the export is where
phones out of vehicles are, not where people walk. Each reference here is one static map, ranked
against every hour with night_score.rho over the same tiles C uses:

- ``street``     metres of street in the tile (the geometry's ``tile_pieces``);
- ``residents``  census residents, shared over tiles by area of each census section;
- ``employees``  ISTAT 2011 employees, the same way (``--employment``, optional).

Day and night are the means over hours 6-19 and 20-5, as C's. With --scores, the Validation runs'
C by season and arm is written beside them.

    python night_cuebiq_baseline.py geometry.pkl --tiles geohash6_tiles.gpkg --census Torino_censusData.gpkg \\
        [--employment Torino_employment.gpkg] [--scores results/validation/scores.csv] --out <new directory>

Writes ``hourly.csv`` (rho by season, hour and reference), ``summary.csv`` (day and night means) and,
with --scores, ``model.csv``.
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

DAY_HOURS, NIGHT_HOURS = list(range(6, 20)), list(range(20, 24)) + list(range(6))


def by_area(tiles: gpd.GeoDataFrame, zones: gpd.GeoDataFrame, column: str) -> pd.Series:
    """A zone count shared over the tiles it overlaps, in proportion to area."""
    zones = zones[[column, "geometry"]].to_crs(tiles.crs)
    zones = zones.assign(zone_area=zones.area)
    pieces = gpd.overlay(zones, tiles[["geohash6", "geometry"]], how="intersection", keep_geom_type=True)
    pieces["share"] = pieces[column] * pieces.area / pieces.zone_area
    return pieces.groupby("geohash6").share.sum()


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("geometry", type=Path)
    parser.add_argument("--tiles", type=Path, required=True)
    parser.add_argument("--census", type=Path, required=True)
    parser.add_argument("--employment", type=Path)
    parser.add_argument("--scores", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True)

    with open(args.geometry, "rb") as handle:
        geo = pickle.load(handle)
    tiles = gpd.read_file(args.tiles)[["geohash6", "geometry"]].to_crs(3003)
    references = {
        "street": geo["tile_pieces"].groupby("geohash6").m.sum(),
        "residents": by_area(tiles, gpd.read_file(args.census), "residents"),
    }
    if args.employment:
        references["employees"] = by_area(tiles, gpd.read_file(args.employment), "employees")

    rows = []
    for season, cq in sorted(geo["cuebiq"].items()):
        for name, values in references.items():
            values = values.reindex(cq.index, fill_value=0.0)
            for hour in range(24):
                rows.append({"season": season, "reference": name, "hour": hour,
                             "tiles": len(cq.index), "rho": night_score.rho(values, cq[hour])})
    hourly = pd.DataFrame(rows)
    hourly.to_csv(args.out / "hourly.csv", index=False)

    summary = []
    for (season, name), group in hourly.groupby(["season", "reference"]):
        r = group.set_index("hour").rho
        summary.append({"season": season, "reference": name,
                        "rho_day": float(np.nanmean(r[DAY_HOURS])),
                        "rho_night": float(np.nanmean(r[NIGHT_HOURS]))})
    summary = pd.DataFrame(summary)
    summary.to_csv(args.out / "summary.csv", index=False)
    print(summary.round(3).to_string(index=False))

    if args.scores:
        scores = pd.read_csv(args.scores)
        columns = ["cuebiq_rho_day", "cuebiq_rho_night"]
        grouped = scores.groupby(["season", "arm"])[columns]
        model = grouped.mean().join(grouped.std().add_suffix("_sd")).reset_index()
        model.to_csv(args.out / "model.csv", index=False)
        print(model.round(3).to_string(index=False))


if __name__ == "__main__":
    main()
