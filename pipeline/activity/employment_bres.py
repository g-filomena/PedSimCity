"""Employment layer for PedSimCity: BRES adapter (cities of England and Wales).

Writes ``src/main/resources/<City>/<City>_employment.gpkg``, the same schema as the ISTAT adapter
(``employment_istat.py``): the people working in each zone, which the activity model reads as the WORK
attraction.

- ``zoneID``     the zone's code (2011 Middle layer Super Output Area, MSOA)
- ``zoneName``   its name
- ``employees``  employees working in the zone, full and part time

Source: ONS, Business Register and Employment Survey, open access (Nomis dataset NM_189_1; Open
Government Licence). Counts are by workplace and rounded; working proprietors and farm agriculture are
not counted. An MSOA holds some 7,000 residents: within one, the model shares the employees out evenly.

    python pipeline/activity/employment_bres.py --city Liverpool \\
        --authorities "Halton,Knowsley,Liverpool,Sefton,St. Helens,Wirral"
"""

from __future__ import annotations

import argparse
import io
import sys
import urllib.parse
import urllib.request
from pathlib import Path

import geopandas as gpd
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ons_zones  # noqa: E402
import paths  # noqa: E402
import provenance  # noqa: E402

DATA_URL = "https://www.nomisweb.co.uk/api/v01/dataset/NM_189_1.data.csv"
BOUNDARIES = "msoa/0"
CODE, NAME = "MSOA11CD", "MSOA11NM"
CODES_PER_REQUEST = 100


def employees(codes: list[str], year: int) -> pd.Series:
    """Employees by workplace zone, all industries."""
    parts = []
    for start in range(0, len(codes), CODES_PER_REQUEST):
        query = {"geography": ",".join(codes[start:start + CODES_PER_REQUEST]), "date": year,
                 "industry": 37748736, "employment_status": 1, "measure": 1, "measures": 20100,
                 "select": "geography_code,industry_name,employment_status_name,obs_value"}
        with urllib.request.urlopen(f"{DATA_URL}?{urllib.parse.urlencode(query)}", timeout=300) as got:
            parts.append(pd.read_csv(io.BytesIO(got.read())))
    table = pd.concat(parts, ignore_index=True)
    described = set(table.INDUSTRY_NAME) | set(table.EMPLOYMENT_STATUS_NAME)
    if described != {"Total", "Employees"}:
        raise ValueError(f"Nomis returned something else than all employees: {sorted(described)}")
    counts = table.set_index("GEOGRAPHY_CODE").OBS_VALUE
    missing = sorted(set(codes) - set(counts.dropna().index))
    if missing or counts.index.duplicated().any():
        raise ValueError(f"no single count for every zone in {year}; missing: {missing[:5]}")
    return counts.astype(float)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    ons_zones.add_arguments(parser)
    parser.add_argument("--year", type=int, default=2023, help="year of the survey (default 2023)")
    args = parser.parse_args()

    zones = ons_zones.zones(args, BOUNDARIES, CODE, NAME)
    zones["employees"] = zones[CODE].map(employees(zones[CODE].tolist(), args.year))
    out = zones.rename(columns={CODE: "zoneID", NAME: "zoneName"})[
        ["zoneID", "zoneName", "employees", "geometry"]]
    edges = paths.require_input(args.city, "edges.gpkg", "the street network")
    out = out.to_crs(gpd.read_file(edges, rows=1).crs)

    target = paths.resources_dir(args.city) / f"{args.city}_employment.gpkg"
    target.unlink(missing_ok=True)
    out.to_file(target, layer=f"{args.city}_employment", driver="GPKG")
    total = int(out.employees.sum())
    print(f"{target.name}: {len(out)} zones, {total} employees")
    provenance.update(args.city, "employment", {
        "written": provenance.now(),
        "source": f"ONS, BRES open access {args.year} (Nomis NM_189_1), employees by 2011 MSOA",
        "urls": [DATA_URL],
        "boundaries": BOUNDARIES,
        "settings": provenance.settings(args),
        "environment": provenance.environment(),
        "output": provenance.file_info(target),
        "employees": total,
    })


if __name__ == "__main__":
    main()
