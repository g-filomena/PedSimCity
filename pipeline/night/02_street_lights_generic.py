"""Step 2 (generic adapter): lamp points with few or no technical attributes.

Every lamp gets the assumed physics below, except what the inventory gives lamp by lamp:

- ``power_w``   rated power, watts
- ``height_m``  mounting height, metres

Either name can end in ``_assumed`` (``height_m_assumed``) for values the inventory's author assumed
and did not measure; they are used the same way and counted as assumed. A lamp without a value takes
the constant. Lamps further than ``MARGIN_M`` from the network's bounding box are left out, so a
regional or national inventory can be given as it is.

Reads <City>_streetlights.gpkg (from inputData/<City>/ or the resources folder) and
writes the intermediate <City>_streetlights_with_radius.gpkg to inputData/<City>/
(the single step-2 output name step 3 consumes, whichever adapter produced it).

`--city` is the city name (folder under inputData/ and resources/, and file prefix).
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


# Assumed lamp physics, for every lamp the inventory gives no value of its own.
ASSUMED_POWER_W = 100.0
ASSUMED_HEIGHT_M = 9.0
ASSUMED_EFFICACY_LM_W = 70.0
# Downward light output ratio, not a utilisation factor - see pipeline/night/lighting.py. 0.80 is the rung
# the Turin adapter gives a road fixture whose technology its inventory does not determine, which is
# the same state of knowledge a bare lamp point leaves you in.
ASSUMED_DLOR = 0.80
# Beyond the reach of any street lamp.
MARGIN_M = 500.0


def lamp_values(lamps: gpd.GeoDataFrame, column: str, default: float) -> tuple[pd.Series, pd.Series]:
    """The value of each lamp, and whether it is a measured one."""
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
    """Reduce any input geometry to points (centroids for non-points), dropping empties."""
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
    # The Turin adapter distinguishes measured from imputed heights too: step 3 reads this column to
    # say how much of a city's lighting rests on an assumption.
    lamps["altezza_source"] = height.map({True: "measured", False: "assumed"})
    print(
        f"{len(lamps)} lamps near the network, of {given}: power measured for {power.sum()}, height "
        f"for {height.sum()}; efficacy {ASSUMED_EFFICACY_LM_W} lm/W and DLOR {ASSUMED_DLOR} assumed"
    )
    lamps["luminous_efficacy"] = ASSUMED_EFFICACY_LM_W
    lamps["dlor"] = ASSUMED_DLOR
    lamps["total_lumens"] = lamps["potenza_w_max"] * lamps["luminous_efficacy"]
    # The only per-lamp quantity step 3 reads, along with the pole height. The radius columns this
    # step used to emit were read by nothing: step 3 sums illuminance and so needs a negligible-
    # contribution cutoff, not a per-lamp service-level reach. See pipeline/night/lighting.py.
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
