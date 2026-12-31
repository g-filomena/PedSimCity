"""Step 1 (England and Wales): prepare the census layer from the 2021 census, by Lower layer Super Output Area (LSOA).

The script writes src/main/resources/<City>/<City>_censusData.gpkg, with the same columns as 01_census_istat.py:
- residents: number of residents of the zone;
- residence_pct: share of the residents of the city that live in the zone;
- female_pct: share of women amongst all the residents, since the LSOA tables do not combine sex and age;
- student_pct, retiree_pct: share of residents aged 15-24 and 65+, amongst those aged 15+.
The share of workers is not available: the simulation uses the same one across the city.

Sources (Open Government Licence), stored in inputData/<City>/ons_census_2021/:
- Census 2021, tables TS008 (sex) and TS007A (age), Nomis. The totals of the two tables differ slightly, because of
  the ONS disclosure control; the residents are obtained from TS008;
- LSOA boundaries, December 2021, ONS Open Geography, simplified (SIMPLIFY_M).

    python pipeline/activity/01_census_ons.py --city Liverpool \
        --authorities "Halton,Knowsley,Liverpool,Sefton,St. Helens,Wirral"
"""

from __future__ import annotations

import argparse
import re
import sys
import urllib.request
import zipfile
from pathlib import Path

import geopandas as gpd
import numpy as np
import pandas as pd
import shapely

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ons_zones  # noqa: E402
import paths  # noqa: E402
import provenance  # noqa: E402

TABLE_URL = "https://www.nomisweb.co.uk/output/census/2021/census2021-{table}.zip"
BOUNDARIES = "LSOA_2021_EW_BFE_V10_RUC/3"
CODE, NAME = "LSOA21CD", "LSOA21NM"
SIMPLIFY_M = 1.0


def table(name: str, folder: Path) -> pd.DataFrame:
    """The function returns a table of the 2021 census by LSOA, downloaded when it is not available locally."""
    archive = folder / f"census2021-{name}.zip"
    if not archive.exists():
        url = TABLE_URL.format(table=name)
        print(f"downloading {url}")
        with urllib.request.urlopen(url, timeout=600) as response:
            archive.write_bytes(response.read())
    with zipfile.ZipFile(archive) as files, files.open(f"census2021-{name}-lsoa.csv") as csv:
        return pd.read_csv(csv).set_index("geography code")


def population(codes, sex: pd.DataFrame, age: pd.DataFrame) -> pd.DataFrame:
    """The function computes the census columns of the zones from the tables TS008 and TS007A."""
    missing = [code for code in codes if code not in sex.index or code not in age.index]
    if missing:
        raise ValueError(f"{len(missing)} zones are not in the census tables, e.g. {missing[:5]}")
    sex, age = sex.loc[codes], age.loc[codes]
    people = sex["Sex: All persons; measures: Value"].to_numpy(dtype="int64")
    women = sex["Sex: Female; measures: Value"].to_numpy(dtype="int64")

    # The bands by the age they start at: "Age: Aged 15 to 19 years", "Age: Aged 85 years and over".
    bands = {column: int(match.group(1)) for column in age.columns
             if (match := re.match(r"Age: Aged (\d+)", column))}
    bands = {column: 0 if "and under" in column else start for column, start in bands.items()}
    if sorted(bands.values()) != list(range(0, 90, 5)):
        raise ValueError(f"unexpected age bands: {sorted(bands.values())}")

    def aged(low, high=999):
        return age[[c for c, start in bands.items() if low <= start < high]].sum(axis=1).to_numpy()

    adults = aged(15)
    if (adults <= 0).any() or (people <= 0).any():
        raise ValueError("a zone has no adult residents")
    return pd.DataFrame({
        "residents": people, "residence_pct": people / people.sum(), "female_pct": women / people,
        "student_pct": aged(15, 25) / adults, "retiree_pct": aged(65) / adults})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    ons_zones.add_arguments(parser)
    args = parser.parse_args()

    folder = paths.raw_dir(args.city) / "ons_census_2021"
    folder.mkdir(parents=True, exist_ok=True)
    zones = ons_zones.zones(args, BOUNDARIES, CODE, NAME)
    zones["geometry"] = shapely.coverage_simplify(zones.geometry.to_numpy(), SIMPLIFY_M)
    out = zones[[CODE, NAME]].join(population(zones[CODE], table("ts008", folder),
                                              table("ts007a", folder)))
    edges = paths.require_input(args.city, "edges.gpkg", "the street network")
    out = gpd.GeoDataFrame(out, geometry=zones.geometry).to_crs(gpd.read_file(edges, rows=1).crs)

    target = paths.resources_dir(args.city) / f"{args.city}_censusData.gpkg"
    target.unlink(missing_ok=True)
    out.to_file(target, layer=f"{args.city}_censusData", driver="GPKG")
    residents = int(out.residents.sum())
    print(f"{target.name}: {len(out)} zones, {residents} residents")
    print(out.groupby(np.array(out[NAME].str.rsplit(" ", n=1).str[0])).residents.agg(["count", "sum"])
          .to_string())
    provenance.update(args.city, "census", {
        "written": provenance.now(),
        "source": "ONS, Census 2021, TS008 and TS007A by LSOA (Nomis); LSOA boundaries, December 2021",
        "urls": [TABLE_URL.format(table=name) for name in ("ts008", "ts007a")],
        "boundaries": BOUNDARIES,
        "settings": provenance.settings(args),
        "environment": provenance.environment(),
        "inputs": [provenance.file_info(folder / f"census2021-{n}.zip") for n in ("ts008", "ts007a")],
        "output": provenance.file_info(target),
        "residents": residents,
    })


if __name__ == "__main__":
    main()
