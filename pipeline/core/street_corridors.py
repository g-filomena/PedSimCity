"""Identify the street each segment of the network belongs to.

In OSM, a street may be represented by several parallel segments: a boulevard and its side roads, a
pedestrian street and its arcades, a road and its sidewalks. The script assigns each segment to a street,
by means of walkscape's street_corridors, so that volumes or lighting values can be aggregated by street.

It writes src/main/resources/<City>/<City>_streets.csv, one row per segment:
- edgeID: the segment;
- street_id: the street; empty when the segment is not part of any street (unnamed roads, crossings, paths);
- street_name: the name of the street, assigned also to its unnamed sidewalks;
- street_role: carriageway, side_road, pedestrian_street, sidewalk, crossing or path.

Side roads are identified in relation to the main road with the same name, which may not be part of the
pedestrian network. The named roads of the area are therefore downloaded from OSM, once, into
inputData/<City>/<City>_osm_roads.gpkg.

The network is not modified. The script should be executed again when the network is rebuilt.

    python pipeline/core/street_corridors.py --city Torino
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cityImage as ci
import geopandas as gpd
import osmnx as ox
from walkscape.streets import street_corridors

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402
import provenance  # noqa: E402


# road classes that can have a side road
ROAD_CLASSES = ["motorway", "trunk", "primary", "secondary", "tertiary", "unclassified",
                "residential"]


def osm_roads(edges: gpd.GeoDataFrame, target) -> gpd.GeoDataFrame:
    """The function loads the named roads within the extent of the network. The roads are downloaded from OSM
    when the file does not exist.

    Parameters
    ----------
    edges: LineString GeoDataFrame
        The street segments GeoDataFrame.
    target: Path
        The path of the file where the roads are stored.

    Returns
    -------
    roads: LineString GeoDataFrame
        The named roads.
    """
    if target.exists():
        return gpd.read_file(target)
    area = edges.union_all().convex_hull.buffer(100.0)
    area = gpd.GeoSeries([area], crs=edges.crs).to_crs(4326).iloc[0]
    tags = {"highway": ROAD_CLASSES + [f"{c}_link" for c in ROAD_CLASSES]}
    print(f"downloading named roads over the network's extent from {ox.settings.overpass_url}")
    features = ci.features_from_osm(area, tags, download_method="polygon", crs=edges.crs)
    features = features[features.geometry.geom_type.isin(["LineString", "MultiLineString"])]
    roads = features[features["name"].notna()].reset_index()
    roads = roads[["id", "highway", "name"] + (["foot"] if "foot" in roads else []) + ["geometry"]]
    roads.to_file(target, layer=target.stem, driver="GPKG")
    return roads


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True, help="folder and file prefix, e.g. Torino")
    parser.add_argument("--max-width", type=float, default=40.0,
                        help="metres between a side road and the higher-class road it runs beside")
    parser.add_argument("--max-gap", type=float, default=250.0,
                        help="metres between two pieces of one named street")
    parser.add_argument("--max-offset", type=float, default=25.0,
                        help="metres from an unnamed walkway to the street it runs alongside")
    parser.add_argument("--max-angle", type=float, default=20.0,
                        help="degrees between two edges taken as parallel")
    parser.add_argument("--overpass-url", default="https://maps.mail.ru/osm/tools/overpass/api",
                        help="Overpass endpoint for the named roads (see 00_city_preparation.py)")
    args = parser.parse_args()
    ox.settings.overpass_url = args.overpass_url
    # the other Overpass instances do not support the slot check of OSMnx
    ox.settings.overpass_rate_limit = False

    source = paths.resources_dir(args.city) / f"{args.city}_edges.gpkg"
    edges = gpd.read_file(source)
    roads_file = paths.raw_dir(args.city) / f"{args.city}_osm_roads.gpkg"
    roads = osm_roads(edges, roads_file)
    streets = street_corridors(edges, max_width=args.max_width, max_gap=args.max_gap,
                               max_offset=args.max_offset, max_angle=args.max_angle,
                               reference_roads=roads)
    table = streets.assign(edgeID=edges["edgeID"].values)[
        ["edgeID", "street_id", "street_name", "street_role"]]

    target = paths.resources_dir(args.city) / f"{args.city}_streets.csv"
    table.to_csv(target, index=False)

    km = edges.length.groupby(streets.street_role.values).sum() / 1000
    print(f"{target.name}: {len(table)} edges, {streets.street_id.nunique()} streets")
    for role, value in km.round(1).items():
        print(f"  {role:18} {value:8.1f} km")
    provenance.update(args.city, "streets", {
        "written": provenance.now(),
        "method": "walkscape.streets.street_corridors",
        "settings": provenance.settings(args),
        "environment": provenance.environment(),
        "inputs": [provenance.file_info(source), provenance.file_info(roads_file)],
        "output": provenance.file_info(target),
        "streets": int(streets.street_id.nunique()),
        "km_by_role": {role: float(value) for role, value in km.round(1).items()},
    })


if __name__ == "__main__":
    main()
