"""Export tagged OSM buildings as PedSimCity activity attractions.

The full building inventory remains in inputData for lighting occlusion. Only
buildings with usable activity tags enter resources, avoiding hundreds of
thousands of unclassified residential footprints in the Java simulation.
"""

from pathlib import Path

import geopandas as gpd


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "inputData" / "Liverpool" / "Liverpool_buildings.gpkg"
OUTPUT = ROOT / "src" / "main" / "resources" / "Liverpool" / "Liverpool_buildings.gpkg"
USES = {
    "office", "commercial", "industrial", "government", "retail", "supermarket",
    "school", "university", "college", "kindergarten", "library",
    "hospital", "clinic", "doctors", "dentist", "pharmacy", "bank", "post_office",
    "restaurant", "cafe", "fast_food", "pub", "bar", "nightclub", "cinema",
    "theatre", "museum", "gallery", "sports_centre", "community_centre",
}


def main() -> None:
    buildings = gpd.read_file(SOURCE)
    tagged = buildings.loc[buildings["type"].isin(USES)].copy()
    if tagged.empty:
        raise ValueError("No OSM building types matched the activity vocabulary")
    tagged.to_file(OUTPUT, layer="Liverpool_buildings", driver="GPKG")
    print(f"Wrote {len(tagged):,} tagged activity buildings to {OUTPUT}")
    print(tagged["type"].value_counts().head(15).to_string())


if __name__ == "__main__":
    main()
