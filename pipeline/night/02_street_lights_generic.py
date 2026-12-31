"""Step 2 (generic): assign the technical attributes to the street lamps of an inventory that only includes their location.

Default values are assigned to each lamp, unless the inventory provides the following columns:
- power_w: power (W);
- height_m: mounting height (m).
Columns named power_w_assumed and height_m_assumed are used in the same way, but their values are counted as assumed.

Lamps farther than MARGIN_M from the extent of the network are excluded; a regional or national inventory can thus be
provided.

Input:
- <City>_streetlights.gpkg, from inputData/<City>/ or src/main/resources/<City>/.
Output:
- inputData/<City>/<City>_streetlights_with_radius.gpkg.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import lighting  # noqa: E402
import paths  # noqa: E402


# values assigned to the lamps without attributes
ASSUMED_POWER_W = 100.0
ASSUMED_HEIGHT_M = 9.0
ASSUMED_EFFICACY_LM_W = 70.0
# downward light output ratio; as for the road luminaires of unknown technology in 02_street_lights_torino.py
ASSUMED_DLOR = 0.80
# distance from the extent of the network beyond which the lamps are excluded (m)
MARGIN_M = 500.0


def lamp_values(lamps: gpd.GeoDataFrame, column: str, default: float) -> tuple[pd.Series, pd.Series]:
    """The function returns the value of an attribute for each lamp, and whether it was measured.

    Parameters
    ----------
    lamps: Point GeoDataFrame
        The street lamps GeoDataFrame.
    column: str
        The name of the attribute.
    default: float
        The value assigned when the attribute is missing.

    Returns
    -------
    values, measured: tuple of Series
        The values and whether they were measured.
    """
    values = pd.Series(float("nan"), index=lamps.index)
    if column in lamps:
        values = pd.to_numeric(lamps[column], errors="coerce")
    values = values.where(values > 0)
    measured = values.notna()
    if f"{column}_assumed" in lamps:
        assumed = pd.to_numeric(lamps[f"{column}_assumed"], errors="coerce")
        values = values.fillna(assumed.where(assumed > 0))
    return values.fillna(default), measured


def to_points(gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """The function converts the geometries into points (centroids), excluding the empty ones."""
    gdf = gdf[gdf.geometry.notnull() & ~gdf.geometry.is_empty].copy()
    non_point = gdf.geometry.type != "Point"
    if non_point.any():
        gdf.loc[non_point, "geometry"] = gdf.loc[non_point, "geometry"].centroid
    return gdf


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Assign lamp physics to lamp-point locations."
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
    args = parser.parse_args()
    city = args.city
    lighting.set_law(args.falloff_law)
    variant = f"_{args.variant}" if args.variant else ""

    lamps_path = paths.require_input(city, "streetlights.gpkg", "lamp-point locations")
    output_path = paths.raw_dir(city) / f"{city}_streetlights_with_radius{variant}.gpkg"

    print(f"city: {city}")
    print(f"Loading lamp-point locations: {lamps_path.name}")

    lamps = gpd.read_file(lamps_path)
    if lamps.empty:
        raise ValueError(f"Lamp-point layer is empty: {lamps_path}")

    lamps = to_points(lamps)
    if lamps.empty:
        raise ValueError(f"No usable point geometries in: {lamps_path}")

    network = gpd.read_file(paths.require_input(city, "edges.gpkg", "the street network"), columns=[])
    lamps = lamps.to_crs(network.crs)
    west, south, east, north = network.total_bounds
    given = len(lamps)
    lamps = lamps.cx[west - MARGIN_M:east + MARGIN_M, south - MARGIN_M:north + MARGIN_M].copy()
    if lamps.empty:
        raise ValueError(f"No lamp of {lamps_path.name} is near the network")

    lamps["potenza_w_max"], power = lamp_values(lamps, "power_w", ASSUMED_POWER_W)
    lamps["altezza_palo_m"], height = lamp_values(lamps, "height_m", ASSUMED_HEIGHT_M)
    # used in step 3 to report the share of assumed heights
    lamps["altezza_source"] = height.map({True: "measured", False: "assumed"})
    print(
        f"{len(lamps)} lamps near the network, of {given}: power measured for {power.sum()}, height "
        f"for {height.sum()}; efficacy {ASSUMED_EFFICACY_LM_W} lm/W and DLOR {ASSUMED_DLOR} assumed"
    )
    lamps["luminous_efficacy"] = ASSUMED_EFFICACY_LM_W
    lamps["dlor"] = ASSUMED_DLOR
    lamps["total_lumens"] = lamps["potenza_w_max"] * lamps["luminous_efficacy"]
    print(f"  {lighting.describe_law()}")
    lamps["downward_intensity_cd"] = lighting.downward_intensity_cd(
        lamps["potenza_w_max"], lamps["luminous_efficacy"], lamps["dlor"]
    )

    if output_path.exists():
        output_path.unlink()

    print(f"Saving to {output_path}...")
    lamps.to_file(output_path, driver="GPKG")
    print("Done.")


if __name__ == "__main__":
    main()
