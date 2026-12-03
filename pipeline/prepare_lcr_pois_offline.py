"""Build provisional OSM-tag POIs for all six LCR authorities from Geofabrik."""

from pathlib import Path

import geopandas as gpd
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "inputData" / "Liverpool"
OUT = ROOT / "src" / "main" / "resources" / "Liverpool"
SOURCES = (
    Path("/Users/akosbalog/Downloads/merseyside-261103-free.gpkg/merseyside.gpkg"),
    Path("/Users/akosbalog/Documents/ChatGPT/PedSim/lcr_source_cheshire/cheshire.gpkg"),
)
boundary = gpd.read_file(RAW / "Liverpool_extent.gpkg").to_crs(27700).geometry.union_all()
bbox = tuple(gpd.GeoSeries([boundary], crs=27700).to_crs(4326).total_bounds)

frames = []
for source in SOURCES:
    for layer in ("gis_osm_pois_free", "gis_osm_pois_a_free"):
        frame = gpd.read_file(source, layer=layer, bbox=bbox).to_crs(27700)
        frame = frame.loc[frame.geometry.intersects(boundary), ["osm_id", "fclass", "name", "geometry"]]
        frames.append(frame)

pois = gpd.GeoDataFrame(pd.concat(frames, ignore_index=True), crs=27700)
pois = pois.drop_duplicates(subset=["osm_id"]).reset_index(drop=True)
pois["poiID"] = range(len(pois))
pois.to_file(OUT / "Liverpool_POIs.gpkg", layer="Liverpool_POIs", driver="GPKG")
print(f"Wrote {len(pois):,} regional OSM POIs")
