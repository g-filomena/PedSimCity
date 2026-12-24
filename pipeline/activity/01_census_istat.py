"""Step 1: build the census layer for PedSimCity — ISTAT adapter (Italian cities).

This script is **ISTAT-specific**: it reads the raw Italian census-section layer
<city>_censusData_raw.gpkg (sezioni di censimento with the ISTAT ``P*`` population
variables) and writes the enriched <city>_censusData.gpkg the Java side loads.

The census is **population structure only** — it drives home spawning, the absolute
population size, the persona mix and each agent's sex. Destination
attraction (work/leisure/night places) is *not* a census matter: it comes from the
OSM use tags on `<City>_POIs.gpkg` and the buildings layer, both produced by
`00_city_preparation.py`.

The *output* schema is country-neutral — it is the contract any national census
adapter must produce (01_census_ons.py does for England and Wales):
- residence_pct       share of the city's residents living in the zone
- residents           absolute per-zone headcount
- female_pct          share of the zone's ADULT (15+) residents who are women
- retiree_pct         share of the zone's ADULT (15+) residents aged 65+   (optional)
- student_pct         share of the zone's ADULT (15+) residents aged 15-24 (optional)
- worker_pct          share of the zone's ADULT (15+) residents employed, 15-64 (optional)
- centroid_lat        latitude (WGS84) of the city centroid, same value on every zone

The last three condition the activity model's persona mix on where agents live (elderly
neighbourhoods spawn more retirees, employed neighbourhoods more workers); they are emitted
only when the raw census carries the ISTAT age bands (P14-P29) / the employment count (P101),
and the Java side falls back to global persona shares without them.

The raw layer keeps the **original ISTAT field names** (``P*``, ``SEZ21_ID``,
``COD_TIPO_S`` …). The ISTAT-to-friendly translation lives in the sidecar workbook
``<City>_census_metaData.xlsx`` (both sheets carry an ``EnglishFieldName`` column): this
adapter reads the raw by its ISTAT names and applies that mapping so the *final product*
carries friendly names only — no ISTAT codes leak into the enriched census the Java side
loads. The workbook is optional; a built-in fallback covers the identifier columns this
step depends on.

The raw census is read from `inputData/<City>/` (or the resources folder) and the
enriched output is written to `src/main/resources/<City>/`; the raw file is left
untouched, so this step is safe to re-run.

`--city` is the city name (folder under inputData/ and resources/, and file prefix).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd
from shapely.geometry import MultiPolygon

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402


# ---------------------------------------------------------------------------
# ISTAT-specific input contract: the raw layer must carry these census variables
# (see <City>_census_metaData.xlsx, sheet metaDataCensus).
# ---------------------------------------------------------------------------

# Total resident population of the census section.
ISTAT_POPULATION_COL = "P1"

# Sex: women aged 15 and over, as a share of the zone's adults (15+). Which groups a model
# then treats as vulnerable is the model's judgement, not the census's; the night module makes
# that call in NightPopulate.
#   P3           females (all ages)
#   P14,P15,P16  residents aged <5 / 5-9 / 10-14, both sexes -> under 15
#   P30,P31,P32  males aged <5 / 5-9 / 10-14                 -> males under 15
# Female under-15s are the difference between the two age blocks, so women 15+ is
# P3 - (under 15 - males under 15), and the denominator is P1 - under 15.
#
# The denominator is the adult population because every agent the model builds is an adult:
# the persona shares are drawn on the same 15+ base, so no agent can be a child.
ISTAT_SEX_COLS = ["P3", "P14", "P15", "P16", "P30", "P31", "P32"]

# Age structure (both sexes, 5-year bands): P14 <5 ... P29 75+. Used to condition the
# activity model's persona mix per zone; optional — skipped when the bands are absent.
ISTAT_UNDER15_COLS = ["P14", "P15", "P16"]   # 0-4, 5-9, 10-14
ISTAT_STUDENT_AGE_COLS = ["P17", "P18"]      # 15-19, 20-24
ISTAT_RETIREE_AGE_COLS = ["P27", "P28", "P29"]  # 65-69, 70-74, 75+

# Employment. P101 is "Popolazione residente - totale occupati di 15-64 anni" (the workbook's own
# definition); P102/P103 split it by sex. It settles the worker persona per zone, replacing a
# global worker/flex ratio that had no source.
#
# There is no enrolment variable anywhere in the 2021 permanent-census section data - only
# educational attainment (P87-P99) - so the student persona still comes from the 15-24 age band,
# and the employed 15-24 appear in both. Persona.sample documents how the two are made disjoint
# and which way the residue leans.
ISTAT_EMPLOYED_COL = "P101"

# Passthrough identifier columns copied into the enriched output. The keys are the ISTAT
# field names in the raw layer; the values are the friendly names the final product uses.
# This is the built-in fallback used when the metadata workbook is absent — the workbook,
# when present, is authoritative and may extend it (see load_field_renames).
FALLBACK_RENAMES = {
    "SEZ21_ID": "censusZoneID",
    "COD_TIPO_S": "censusZoneTypeID",
    "TIPO_LOC": "areaType",
    "LOC21_ID": "areaID",
}


def load_field_renames(city: str) -> dict[str, str]:
    """ISTAT field name -> friendly name, read from ``<City>_census_metaData.xlsx``.

    In both metadata sheets the first column is the ISTAT field name and the
    ``EnglishFieldName`` column is the friendly name the model uses; identity entries
    (unchanged name) are dropped. Falls back to :data:`FALLBACK_RENAMES` when the workbook
    is missing, so the step still runs on a bare checkout. The identifier columns this step
    depends on are always guaranteed present.
    """
    meta = paths.find_input(city, "census_metaData.xlsx")
    if meta is None:
        print("no census metadata workbook: using built-in ISTAT->friendly identifier renames")
        return dict(FALLBACK_RENAMES)

    try:
        sheets = pd.read_excel(meta, sheet_name=None, engine="openpyxl")
    except ImportError:
        # The docstring promises the workbook is optional. It was not: without openpyxl this
        # raised and took the whole step with it, which is how a machine with a slightly older
        # conda env could not rebuild a census at all.
        print("openpyxl not installed: using built-in ISTAT->friendly identifier renames")
        return dict(FALLBACK_RENAMES)

    renames: dict[str, str] = {}
    for _, df in sheets.items():
        if df.empty or "EnglishFieldName" not in df.columns:
            continue
        istat_col = df.columns[0]  # italianFieldName / NOME CAMPO
        for _, row in df.iterrows():
            src = str(row[istat_col]).strip()
            dst = str(row["EnglishFieldName"]).strip()
            if not src or not dst or src.lower() == "nan" or dst.lower() == "nan":
                continue
            if src != dst:
                renames[src] = dst
    for src, dst in FALLBACK_RENAMES.items():
        renames.setdefault(src, dst)
    print(f"census metadata loaded ({meta.name}): {len(renames)} ISTAT->friendly field renames")
    return renames


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Build the unified census layer for PedSimCity from raw ISTAT "
                    "census sections (Italian cities only)."
    )
    parser.add_argument("--city", required=True,
                        help="City name: folder under inputData/ and src/main/resources/, "
                             "and the <City>_* file prefix.")
    args = parser.parse_args()
    city = args.city

    # Raw ISTAT census in, enriched census out. Keeping them as distinct files leaves the raw
    # source (with all the P* columns) intact, so this step stays re-runnable and non-destructive.
    raw_census = paths.require_input(city, "censusData_raw.gpkg", "raw ISTAT census")
    output_path = paths.resources_dir(city) / f"{city}_censusData.gpkg"

    print(f"city      : {city}")
    print(f"raw census: {raw_census}")
    print(f"output    : {output_path}")

    gdf = gpd.read_file(raw_census)
    if gdf.empty:
        raise ValueError(f"Raw census layer is empty: {raw_census}")

    print("CRS:", gdf.crs)
    if ISTAT_POPULATION_COL not in gdf.columns:
        raise KeyError(
            f"Required ISTAT population column {ISTAT_POPULATION_COL} not found in census "
            "data. This adapter expects Italian census sections; other countries need "
            "their own adapter producing the same output schema."
        )

    pop = pd.to_numeric(gdf[ISTAT_POPULATION_COL], errors="coerce").fillna(0.0)
    total = pop.sum()
    gdf["residence_pct"] = (pop / total) if total > 0 else 0.0
    # Absolute per-zone residents (P1). Java sums this on import to drive the population when present,
    # so the sampling fraction applies to the real census headcount instead of a user-entered number.
    gdf["residents"] = pop.round().astype("int64")

    missing_sex_cols = sorted(set(ISTAT_SEX_COLS) - set(gdf.columns))
    if missing_sex_cols:
        raise ValueError(
            "Missing required ISTAT sex/age census columns in "
            f"{raw_census}: {missing_sex_cols}. "
            "Expected columns are: P3 all females; P14/P15/P16 under-15 both sexes; "
            "P30/P31/P32 male under-15."
        )

    def _col_sum(cols):
        return sum(
            (pd.to_numeric(gdf[c], errors="coerce").fillna(0.0) for c in cols),
            start=pd.Series(0.0, index=gdf.index),
        )

    under_15 = _col_sum(ISTAT_UNDER15_COLS)
    male_under_15 = _col_sum(["P30", "P31", "P32"])
    women_15_plus = _col_sum(["P3"]) - (under_15 - male_under_15)
    adults = (pop - under_15).clip(lower=0.0)
    gdf["female_pct"] = (
        (women_15_plus.clip(lower=0.0) / adults.replace(0, pd.NA))
        .fillna(0.0)
        .clip(0.0, 1.0)
    )

    # Optional persona shares from the age bands: share of the zone's ADULT (15+) residents
    # who are 65+ (retirees) or 15-24 (student age). Children are excluded from the
    # denominator because the simulation population is adults.
    age_cols = ISTAT_UNDER15_COLS + ISTAT_STUDENT_AGE_COLS + ISTAT_RETIREE_AGE_COLS
    if all(c in gdf.columns for c in age_cols):
        def _col_sum(cols):
            return sum(
                (pd.to_numeric(gdf[c], errors="coerce").fillna(0.0) for c in cols),
                start=pd.Series(0.0, index=gdf.index),
            )

        adults = (pop - _col_sum(ISTAT_UNDER15_COLS)).clip(lower=0.0)
        adults_safe = adults.replace(0, pd.NA)
        gdf["retiree_pct"] = (
            (_col_sum(ISTAT_RETIREE_AGE_COLS) / adults_safe).fillna(0.0).clip(0.0, 1.0)
        )
        gdf["student_pct"] = (
            (_col_sum(ISTAT_STUDENT_AGE_COLS) / adults_safe).fillna(0.0).clip(0.0, 1.0)
        )
        print("age structure found (P14-P29): per-zone retiree_pct / student_pct emitted")

        # Workers from the census rather than from a residual: the share of the zone's adults who
        # are employed. Same denominator as the two above, so the four persona shares live on one
        # scale and flex is what is left over.
        if ISTAT_EMPLOYED_COL in gdf.columns:
            employed = pd.to_numeric(gdf[ISTAT_EMPLOYED_COL], errors="coerce").fillna(0.0)
            gdf["worker_pct"] = (employed / adults_safe).fillna(0.0).clip(0.0, 1.0)
            print(f"employment found ({ISTAT_EMPLOYED_COL}): per-zone worker_pct emitted")
        else:
            print(
                f"no employment column ({ISTAT_EMPLOYED_COL}): worker/flex split stays global "
                "in the model"
            )
    else:
        print("no full age structure (P14-P29): persona shares stay global in the model")

    # Where the city is, in degrees. The simulation's seasonal daylight model needs a latitude and
    # had a hardcoded 53.4 (Liverpool) applied to every city - an 8-degree error on Turin, which
    # moves midsummer sunset by the better part of an hour. That matters most to the night module,
    # whose entire subject is what happens after dark. Taken from the data rather than a table:
    # the centroid of the census sections, reprojected to WGS84.
    centroid = gdf.geometry.union_all().centroid
    lat = gpd.GeoSeries([centroid], crs=gdf.crs).to_crs(4326).iloc[0].y
    gdf["centroid_lat"] = float(lat)
    print(f"city centroid latitude (WGS84): {lat:.4f}")

    gdf = gdf.reset_index(drop=True)

    n_res = int((gdf["residence_pct"] > 0).sum())
    print(f"{len(gdf)} zones | residents={int(total)} | residential zones={n_res}")

    # Translate the raw ISTAT field names to the friendly names the final product exposes,
    # using the metadata workbook (built-in fallback for the identifier columns otherwise).
    # Derived columns above were computed from the ISTAT P* names, which the mapping leaves
    # untouched; only passthrough identifiers (SEZ21_ID, COD_TIPO_S, …) are renamed here.
    renames = load_field_renames(city)
    active = {src: dst for src, dst in renames.items() if src in gdf.columns}
    gdf = gdf.rename(columns=active)
    if active:
        print("ISTAT->friendly renames applied: "
              + ", ".join(f"{s}->{d}" for s, d in sorted(active.items())))

    keep = [
        "censusZoneID",
        "censusZoneTypeID",
        "residence_pct",
        "residents",
        "female_pct",
        "retiree_pct",
        "student_pct",
        "worker_pct",
        "centroid_lat",
        "geometry",
    ]
    keep = [c for c in keep if c in gdf.columns]
    out = gdf[keep].copy()

    # Repair invalid geometries. geopandas/GDAL tolerate them, but GeoMason's GeoPackage importer
    # returns a null geometry for an invalid feature and then NPEs on read — which drops the whole
    # census layer in the Java sim. buffer(0) fixes invalid polygons in place, keeping them polygonal.
    invalid_mask = ~out.geometry.is_valid
    n_invalid = int(invalid_mask.sum())
    if n_invalid:
        fixed = out.loc[invalid_mask, "geometry"].buffer(0)
        # buffer(0) can return a single Polygon; keep the layer uniformly MultiPolygon.
        fixed = fixed.apply(lambda g: MultiPolygon([g]) if g.geom_type == "Polygon" else g)
        out.loc[invalid_mask, "geometry"] = fixed
        print(f"repaired {n_invalid} invalid geometr{'y' if n_invalid == 1 else 'ies'} for MASON")

    if output_path.exists():
        output_path.unlink()
    out.to_file(output_path, driver="GPKG")

    print(f"saved: {output_path}")
    print(out.drop(columns="geometry").describe())


if __name__ == "__main__":
    main()
