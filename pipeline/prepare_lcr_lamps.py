"""Clip the OS NGD lamp inventory to Liverpool City Region plus an edge buffer.

The buffer keeps lamps just outside a borough boundary that may illuminate a
street inside it. The original inventory in the previous checkout is untouched.
"""

from pathlib import Path

import geopandas as gpd


city = Path(__file__).resolve().parents[1] / "inputData" / "Liverpool"
extent = gpd.read_file(city / "Liverpool_extent.gpkg").to_crs(27700)
region = extent.geometry.union_all().buffer(100)
source = city / "Liverpool_streetlights.gpkg"
lamps = gpd.read_file(source).to_crs(27700)
selected = lamps.loc[lamps.geometry.within(region)].copy()
if selected.empty:
    raise RuntimeError("No lamps in the six-authority extent; check the CRS and input")
output = city / "Liverpool_streetlights_regional.gpkg"
selected.to_file(output, driver="GPKG", layer="Liverpool_streetlights")
print(f"OS lamps in six-authority region + 100 m: {len(selected):,} / {len(lamps):,}")
original = city / "Liverpool_streetlights_all.gpkg"
source.rename(original)
output.rename(source)
print(f"Wrote {source}; retained uncut inventory at {original}")
