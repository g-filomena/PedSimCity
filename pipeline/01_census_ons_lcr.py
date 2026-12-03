"""Build the Liverpool City Region census layer from official 2021 LSOA tables.

Inputs are Nomis/ONS bulk TS008 (sex), TS007A (five-year age bands), and
ONS Open Geography 2021 LSOA boundary polygons. The sex ratio is for all
residents, not strictly adults: TS008 does not cross-tabulate sex and age.
"""

from pathlib import Path
from zipfile import ZipFile

import geopandas as gpd
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "inputData" / "Liverpool"
OUTPUT = ROOT / "src" / "main" / "resources" / "Liverpool" / "Liverpool_censusData.gpkg"
LCR_PREFIXES = ("Halton ", "Knowsley ", "Liverpool ", "Sefton ", "St. Helens ", "Wirral ")


def nomis_lsoa(stem: str) -> pd.DataFrame:
    with ZipFile(INPUT / f"census2021-{stem}.zip") as archive:
        with archive.open(f"census2021-{stem}-lsoa.csv") as csv:
            return pd.read_csv(csv).set_index("geography code")


def main() -> None:
    zones = gpd.read_file(INPUT / "lcr_lsoa2021_candidates.geojson")
    zones = zones[zones.LSOA21NM.str.startswith(LCR_PREFIXES)].copy()
    if len(zones) != 1003:
        raise ValueError(f"Expected 1003 LCR 2021 LSOAs; found {len(zones)}")
    if zones.LSOA21CD.duplicated().any():
        raise ValueError("Duplicate LSOA codes in boundary source")

    sex = nomis_lsoa("ts008")
    age = nomis_lsoa("ts007a")
    codes = zones.LSOA21CD.to_list()
    if not (set(codes) <= set(sex.index) and set(codes) <= set(age.index)):
        raise ValueError("Missing LCR zones in Nomis census tables")

    people = sex.loc[codes, "Sex: All persons; measures: Value"].to_numpy(dtype="int64")
    women = sex.loc[codes, "Sex: Female; measures: Value"].to_numpy(dtype="int64")
    men = sex.loc[codes, "Sex: Male; measures: Value"].to_numpy(dtype="int64")
    if not ((women + men) == people).all():
        raise ValueError("TS008 sex totals differ from residents")
    # ONS perturbs small counts independently in each table, so TS007A and
    # TS008 totals are not required to match exactly.
    age_total = age.loc[codes, "Age: Total"].to_numpy(dtype="int64")

    under_15 = age.loc[codes, [
        "Age: Aged 4 years and under", "Age: Aged 5 to 9 years", "Age: Aged 10 to 14 years"
    ]].sum(axis=1).to_numpy(dtype="int64")
    age_15_24 = age.loc[codes, [
        "Age: Aged 15 to 19 years", "Age: Aged 20 to 24 years"
    ]].sum(axis=1).to_numpy(dtype="int64")
    age_65_plus = age.loc[codes, [c for c in age.columns if c.startswith("Age: Aged ") and
        ("65 to" in c or "70 to" in c or "75 to" in c or "80 to" in c or "85 years" in c)
    ]].sum(axis=1).to_numpy(dtype="int64")
    adults = age_total - under_15
    if (adults <= 0).any():
        raise ValueError("LSOA has no adult residents")

    zones["residents"] = people
    zones["residence_pct"] = people / people.sum()
    zones["female_pct"] = women / people  # all-age approximation; see module docstring
    zones["student_pct"] = age_15_24 / adults  # student-age proxy, as in the Torino adapter
    zones["retiree_pct"] = age_65_plus / adults  # 65+ proxy, as in the Torino adapter
    zones = zones[["LSOA21CD", "LSOA21NM", "residents", "residence_pct",
                   "female_pct", "student_pct", "retiree_pct", "geometry"]].to_crs(27700)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    zones.to_file(OUTPUT, layer="Liverpool_censusData", driver="GPKG")
    print(f"Wrote {len(zones):,} zones and {people.sum():,} residents to {OUTPUT}")
    for name in ("Halton", "Knowsley", "Liverpool", "Sefton", "St. Helens", "Wirral"):
        rows = zones.LSOA21NM.str.startswith(name + " ")
        print(f"  {name}: {rows.sum()} zones, {zones.loc[rows, 'residents'].sum():,} residents")


if __name__ == "__main__":
    main()
