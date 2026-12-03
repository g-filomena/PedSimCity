"""Prepare a provisional six-authority LCR street network from Geofabrik extracts.

Overpass timed out on the full region. Geofabrik roads do not retain all OSM access
tags, so this is a provisional walk network for a night-module smoke test, not a
validated pedestrian network. The preparation provenance says so explicitly.
"""

from __future__ import annotations

import json
from pathlib import Path

import cityImage as ci
import geopandas as gpd
import networkx as nx
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "inputData" / "Liverpool"
OUT = ROOT / "src" / "main" / "resources" / "Liverpool"
MERSEYSIDE = Path("/Users/akosbalog/Downloads/merseyside-261103-free.gpkg/merseyside.gpkg")
CHESHIRE = Path("/Users/akosbalog/Documents/ChatGPT/PedSim/lcr_source_cheshire/cheshire.gpkg")
SOURCES = (MERSEYSIDE, CHESHIRE)
CRS = "EPSG:27700"

areas = gpd.read_file(RAW / "Liverpool_extent.gpkg").to_crs(CRS)
boundary = areas.geometry.union_all().buffer(100)
bbox_wgs84 = tuple(areas.to_crs(4326).total_bounds)


def load_source(layer: str) -> gpd.GeoDataFrame:
    frames = []
    for source in SOURCES:
        frame = gpd.read_file(source, layer=layer, bbox=bbox_wgs84).to_crs(CRS)
        frame = frame.loc[frame.geometry.intersects(boundary)].copy()
        print(f"{source.name}: {len(frame):,} {layer}", flush=True)
        frames.append(frame)
    combined = gpd.GeoDataFrame(pd.concat(frames, ignore_index=True), crs=CRS)
    # The two source extracts overlap close to the county boundary.
    combined = combined.drop_duplicates(subset=["osm_id"]).reset_index(drop=True)
    return combined


def main() -> None:
    roads = load_source("gis_osm_roads_free")
    forbidden = {"motorway", "motorway_link", "trunk", "trunk_link", "busway"}
    roads = roads.loc[~roads.fclass.isin(forbidden)].copy()
    roads["highway"] = roads.fclass.str.replace(r"^track_grade[1-5]$", "track", regex=True)
    roads["roadType"] = roads.highway
    roads["ped"] = "provisional"
    print(f"Constructing network from {len(roads):,} line features", flush=True)
    nodes, edges = ci.network_from_lines(
        roads[["geometry", "highway", "roadType", "ped", "name"]],
        CRS,
        other_columns=["highway", "roadType", "ped", "name"],
    )
    print(f"Raw network: {len(nodes):,} nodes, {len(edges):,} edges", flush=True)
    # On this regional extract, the full cityImage simplifier repeatedly groups
    # ~100k edges and is excessively slow. Repair shared un-noded vertices first,
    # then retain the navigable largest component. Do not remove islands before
    # noding: that can discard legitimate streets that become connected after it.
    nodes, edges = ci.fix_network_topology(nodes, edges)
    edges = edges.loc[edges.u != edges.v].copy()
    graph = nx.Graph()
    graph.add_edges_from(edges[["u", "v"]].itertuples(index=False, name=None))
    components = sorted((len(c) for c in nx.connected_components(graph)), reverse=True)
    print(f"After vertex noding: {len(nodes):,} nodes, {len(edges):,} edges; "
          f"largest components {components[:8]}", flush=True)
    nodes, edges = ci.remove_disconnected_islands(nodes, edges)
    print(f"Navigable largest component: {len(nodes):,} nodes, {len(edges):,} edges", flush=True)
    nodes = nodes.set_crs(CRS, allow_override=True)
    edges = edges.set_crs(CRS, allow_override=True)
    # A degree score is a placeholder for cityImage's weighted betweenness, which
    # is prohibitively expensive at this regional size. Do not interpret it as Bc.
    degrees = pd.concat([edges.u, edges.v]).value_counts()
    nodes["Bc_Rd"] = nodes.nodeID.map(degrees).fillna(0).astype(float)
    nodes["district"] = 0
    nodes["gateway"] = 0
    edges["lit"] = 0  # measured lux, not an unsupported OSM flag, decides lighting

    OUT.mkdir(exist_ok=True)
    nodes.to_file(OUT / "Liverpool_nodes.gpkg", layer="Liverpool_nodes", driver="GPKG")
    edges.to_file(OUT / "Liverpool_edges.gpkg", layer="Liverpool_edges", driver="GPKG")

    buildings = load_source("gis_osm_buildings_a_free")
    buildings = buildings.loc[buildings.geometry.intersects(boundary)].copy()
    buildings["buildingID"] = range(len(buildings))
    buildings.to_file(RAW / "Liverpool_buildings.gpkg", layer="Liverpool_buildings", driver="GPKG")
    print(f"Lighting occluders: {len(buildings):,} buildings", flush=True)

    (RAW / "offline_network_provenance.json").write_text(json.dumps({
        "sources": [str(s) for s in SOURCES],
        "boundary": "ONS May 2025 six LADs + 100m buffer",
        "crs": CRS,
        "roads": len(edges),
        "nodes": len(nodes),
        "buildings": len(buildings),
        "limitations": [
            "Geofabrik fclass lacks full OSM foot/access/sidewalk tags",
            "motorway, trunk and busway excluded; service roads provisionally retained",
            "Bc_Rd holds node degree placeholder, not weighted betweenness",
            "district/gateway are placeholders; barriers and activity data absent",
        ],
    }, indent=2) + "\n")


if __name__ == "__main__":
    main()
