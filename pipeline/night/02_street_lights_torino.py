"""Step 2 (Turin): assign the technical attributes to the street lamps of Turin.

The script uses the attributes of the open data inventory "Punti Luce" (potenza_w_max, altezza_palo_m, tecnologia,
uso_ottica, tipo_supporto) and can be used with inventories that have the same structure. Missing values are assigned as
follows:
- power: median of the lamps with the same technology;
- mounting height: on the basis of the support type (see impute_mounting_height).

Input:
- <City>_puntiLuce.gpkg, from inputData/<City>/ or src/main/resources/<City>/.
Output:
- inputData/<City>/<City>_streetlights_with_radius.gpkg.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import lighting  # noqa: E402
import paths  # noqa: E402


# values assigned when the medians cannot be computed
DEFAULT_POWER_W = 100.0
DEFAULT_HEIGHT_M = 9.0
DEFAULT_EFFICACY_LM_W = 70.0

# mounting height of the lamps without a pole, such as wall and arcade luminaires (m). It is an assumption: the
# standards do not prescribe a height, apart from a minimum of 2.8 m (CEI 64-8/7, section 714). The effect of
# other values is reported in pipeline/README.md.
NO_POLE_HEIGHT_M = 4.0

LUMINOUS_EFFICACY_MAP = {
    "LED / probabile LED": 120,
    "scarica / HID-CDM-HQL": 90,
    "non determinata": 70,
}
# downward light output ratio by technology and optic. The efficacy of a LED refers to the luminaire, therefore its
# ratio is 1.0; that of a discharge lamp refers to the lamp alone. The values are assumptions (see
# pipeline/README.md).
DLOR_BY_CLASS = {
    ("led", "road"): 1.00,
    ("led", "decorative"): 0.85,
    ("discharge", "road"): 0.80,
    ("discharge", "decorative"): 0.55,
}


def remove_existing(path: Path) -> None:
    if path.exists():
        path.unlink()


def text_column(frame: gpd.GeoDataFrame, column: str) -> pd.Series:
    """The function returns a text column in lower case, with empty strings when values, or the column, are missing."""
    if column not in frame.columns:
        return pd.Series("", index=frame.index, dtype="object")
    return frame[column].astype("object").fillna("").astype(str).str.strip().str.lower()


def downward_light_output_ratios(punti: gpd.GeoDataFrame) -> pd.Series:
    """The function assigns the downward light output ratio to each lamp, on the basis of its technology and of its optic (road
    or decorative). Lamps of unknown technology are considered discharge lamps, as the older part of the inventory.

    Parameters
    ----------
    punti: Point GeoDataFrame
        The street lamps GeoDataFrame.

    Returns
    -------
    dlor: Series
        The downward light output ratio of each lamp.
    """
    technology = np.where(text_column(punti, "tecnologia").str.contains("led"), "led", "discharge")
    optic = np.where(
        text_column(punti, "uso_ottica").str.contains("storico|decorativo", regex=True),
        "decorative",
        "road",
    )
    dlor = pd.Series(
        [DLOR_BY_CLASS[(t, o)] for t, o in zip(technology, optic)],
        index=punti.index,
        dtype="float64",
    )
    print("  downward light output ratio:")
    for value, count in dlor.value_counts().sort_index(ascending=False).items():
        print(f"    {value:.2f} {count:>17} ({100.0 * count / len(dlor):.1f}%)")
    print(f"    mean {dlor.mean():.3f}")
    return dlor


def numeric_column(frame: gpd.GeoDataFrame, column: str, default: float) -> pd.Series:
    if column not in frame.columns:
        return pd.Series(default, index=frame.index, dtype="float64")
    return pd.to_numeric(frame[column], errors="coerce")


def impute_mounting_height(punti: gpd.GeoDataFrame, no_pole_height: float) -> None:
    """The function assigns the missing mounting heights and stores their origin in the column "altezza_source":
    - measured: the height is available in the inventory;
    - support_median: median of the lamps with the same support type;
    - no_pole_assumed: no_pole_height, when none of the lamps with the same support type has a height (e.g. luminaires
      without a pole);
    - global_median: median of all the lamps, when the support type is not available;
    - default: DEFAULT_HEIGHT_M, when the inventory does not include any height.

    Parameters
    ----------
    punti: Point GeoDataFrame
        The street lamps GeoDataFrame, modified in place.
    no_pole_height: float
        Height assigned to the lamps without a pole (m).
    """
    measured = punti["altezza_palo_m"].copy()
    punti["altezza_source"] = np.where(measured.notna(), "measured", None)

    if "tipo_supporto" in punti.columns:
        support = punti["tipo_supporto"].astype("object").fillna("").astype(str).str.strip().str.lower()
        # medians are computed on the measured heights only
        group_median = measured.groupby(support).transform("median")

        from_group = measured.isna() & group_median.notna()
        punti.loc[from_group, "altezza_palo_m"] = group_median[from_group]
        punti.loc[from_group, "altezza_source"] = "support_median"

        no_pole = measured.isna() & group_median.isna()
        punti.loc[no_pole, "altezza_palo_m"] = no_pole_height
        punti.loc[no_pole, "altezza_source"] = "no_pole_assumed"

    still_missing = punti["altezza_palo_m"].isna()
    if still_missing.any():
        global_median = measured.median()
        if pd.isna(global_median):
            punti.loc[still_missing, "altezza_palo_m"] = DEFAULT_HEIGHT_M
            punti.loc[still_missing, "altezza_source"] = "default"
        else:
            punti.loc[still_missing, "altezza_palo_m"] = global_median
            punti.loc[still_missing, "altezza_source"] = "global_median"

    counts = punti["altezza_source"].value_counts()
    total = len(punti)
    print("  mounting height:")
    for source, count in counts.items():
        note = f"  at the stated {no_pole_height} m" if source == "no_pole_assumed" else ""
        print(f"    {source:<16} {count:>7} ({100.0 * count / total:.1f}%){note}")
    invented = int(counts.get("default", 0))
    if invented:
        print(
            f"    WARNING: {invented} lamps have no measured height and no support type to impute "
            f"from; they are running on the flat {DEFAULT_HEIGHT_M} m assumption."
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Calculate per-lamp street-light physics from a puntiLuce inventory."
    )
    parser.add_argument("--city", required=True,
                        help="City name: folder under inputData/ and src/main/resources/, "
                             "and the <City>_* file prefix.")
    parser.add_argument("--falloff-law", choices=lighting.LAW_CHOICES, default=lighting.FALLOFF_LAW,
                        help="Photometric falloff law for this run. It sets the flux "
                             "normalisation, so step 3 must be given the same one. "
                             "See pipeline/night/lighting.py.")
    parser.add_argument("--variant", default="",
                        help="Suffix for this run's output (e.g. 'lambertian'), so a falloff-law "
                             "comparison does not overwrite the canonical step-2 file.")
    parser.add_argument("--no-pole-height", type=float, default=NO_POLE_HEIGHT_M,
                        help="Mounting height (m) for lamps whose support type has no measured "
                             "height anywhere. It has no source, so it exists as a flag: run the "
                             "pipeline at two values and report how far the answer moves.")
    args = parser.parse_args()
    city = args.city
    lighting.set_law(args.falloff_law)
    variant = f"_{args.variant}" if args.variant else ""

    punti_path = paths.require_input(city, "puntiLuce.gpkg", "puntiLuce lamp inventory")
    output_path = paths.raw_dir(city) / f"{city}_streetlights_with_radius{variant}.gpkg"

    print(f"city: {city}")
    print(f"Loading puntiLuce inventory: {punti_path.name}")

    punti = gpd.read_file(punti_path)
    if punti.empty:
        raise ValueError(f"Lamp inventory is empty: {punti_path}")
    punti = punti[punti.geometry.notnull() & ~punti.geometry.is_empty].copy()

    print("Cleaning data...")
    punti["potenza_w_max"] = numeric_column(punti, "potenza_w_max", np.nan)
    punti["altezza_palo_m"] = numeric_column(punti, "altezza_palo_m", np.nan)
    punti["braccio_l_m_max"] = numeric_column(punti, "braccio_l_m_max", 0.0)

    punti.loc[punti["potenza_w_max"] > 500, "potenza_w_max"] = np.nan

    if "tecnologia" in punti.columns:
        punti["potenza_w_max"] = punti["potenza_w_max"].fillna(
            punti.groupby("tecnologia")["potenza_w_max"].transform("median")
        )

    global_power_median = punti["potenza_w_max"].median()
    punti["potenza_w_max"] = punti["potenza_w_max"].fillna(
        global_power_median if not pd.isna(global_power_median) else DEFAULT_POWER_W
    )

    impute_mounting_height(punti, args.no_pole_height)
    punti["braccio_l_m_max"] = punti["braccio_l_m_max"].fillna(0.0)

    if "tecnologia" in punti.columns:
        punti["luminous_efficacy"] = (
            punti["tecnologia"].map(LUMINOUS_EFFICACY_MAP).fillna(DEFAULT_EFFICACY_LM_W)
        )
    else:
        punti["luminous_efficacy"] = DEFAULT_EFFICACY_LM_W

    punti["dlor"] = downward_light_output_ratios(punti)

    print(f"Calculating physics: lumens and downward intensity ({lighting.describe_law()})...")
    punti["total_lumens"] = punti["potenza_w_max"] * punti["luminous_efficacy"]
    punti["downward_intensity_cd"] = lighting.downward_intensity_cd(
        punti["potenza_w_max"], punti["luminous_efficacy"], punti["dlor"]
    )

    print(f"Saving to {output_path}...")
    remove_existing(output_path)
    punti.to_file(output_path, driver="GPKG")
    print("Done.")


if __name__ == "__main__":
    main()
