"""Build a provisional Busan night-module dataset from the supplied local bundle.

This is a runnable pilot, not a calibrated lighting or pedestrian-access model.
Security-light power and mounting height are assumed; no building occlusion,
resident census, pedestrian access tags, or citywide streetlight inventory exist
in the bundle. See BUSAN.md before interpreting outputs.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cityImage as ci
import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd
import shapely
from scipy.spatial import cKDTree


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "src/main/resources/Busan"
CRS = "EPSG:5179"
SAMPLE_SPACING_M = 15.0
MAX_LAMPS_PER_SAMPLE = 16
LAMP_SEARCH_M = 75.0


def source_files(bundle: Path) -> tuple[Path, Path]:
    roads = list(bundle.glob("1. road centerline_shpfile/*.shp"))
    if len(roads) != 1:
        raise FileNotFoundError("Expected one road-centreline shapefile in the Busan bundle")
    lights = bundle / "4-2. security_lights_busan_eng.csv"
    if not lights.is_file():
        raise FileNotFoundError(lights)
    return roads[0], lights


def build_network(road_path: Path) -> tuple[gpd.GeoDataFrame, gpd.GeoDataFrame]:
    roads = gpd.read_file(road_path).to_crs(CRS)
    roads = roads.loc[roads.geometry.notna() & ~roads.geometry.is_empty].copy()
    # The source is a road centreline, not a pedestrian network. Preserve the
    # original class instead of inventing walk-access or OSM highway tags.
    roads["roadType"] = roads["SCLS"].fillna("unknown")
    roads["highway"] = "unclassified"
    roads["ped"] = "unverified"
    roads["name"] = roads["NAME"].fillna("").astype(str)
    nodes, edges = ci.network_from_lines(
        roads[["geometry", "highway", "roadType", "ped", "name"]],
        CRS,
        other_columns=["highway", "roadType", "ped", "name"],
    )
    nodes, edges = ci.fix_network_topology(nodes, edges)
    edges = edges.loc[edges.u != edges.v].copy()
    graph = nx.Graph()
    graph.add_edges_from(edges[["u", "v"]].itertuples(index=False, name=None))
    print(f"Topological components: {nx.number_connected_components(graph):,}", flush=True)
    nodes, edges = ci.remove_disconnected_islands(nodes, edges)
    nodes = nodes.set_crs(CRS, allow_override=True)
    edges = edges.set_crs(CRS, allow_override=True)
    degrees = pd.concat([edges.u, edges.v]).value_counts()
    nodes["Bc_Rd"] = nodes.nodeID.map(degrees).fillna(0).astype(float)
    nodes["district"] = 0
    nodes["gateway"] = 0
    edges["lit"] = 0
    nodes.to_file(OUT / "Busan_nodes.gpkg", layer="Busan_nodes", driver="GPKG")
    edges.to_file(OUT / "Busan_edges.gpkg", layer="Busan_edges", driver="GPKG")
    print(f"Network: {len(nodes):,} nodes, {len(edges):,} edges", flush=True)
    return nodes, edges


def build_lamps(bundle: Path, citywide_path: Path) -> gpd.GeoDataFrame:
    frames = []
    for filename in (
        citywide_path.name,
        "4-1. security_lights_suteong-gu_eng.csv",
    ):
        frame = pd.read_csv(bundle / filename)
        frame = frame.dropna(subset=["longitude", "latitude"]).copy()
        frame["lamp_type"] = "security"
        frame["power_w_assumed"] = 30.0
        frame["height_m_assumed"] = 5.0
        frames.append(frame[["longitude", "latitude", "lamp_type", "power_w_assumed", "height_m_assumed"]])
    street = pd.read_csv(bundle / "4-1. streetlights_suyeong-gu_eng.csv")
    street = street.dropna(subset=["longitude", "latitude"]).copy()
    street["lamp_type"] = "streetlight_suyeong"
    street["power_w_assumed"] = pd.to_numeric(street.lamp_power_w, errors="coerce").fillna(80.0)
    street["height_m_assumed"] = 8.0
    frames.append(street[["longitude", "latitude", "lamp_type", "power_w_assumed", "height_m_assumed"]])
    lamps = pd.concat(frames, ignore_index=True)
    # The Suyeong security inventory overlaps the citywide security inventory.
    lamps["lon_key"] = lamps.longitude.round(6)
    lamps["lat_key"] = lamps.latitude.round(6)
    lamps = lamps.drop_duplicates(["lon_key", "lat_key", "lamp_type"]).drop(columns=["lon_key", "lat_key"])
    lamps = gpd.GeoDataFrame(
        lamps,
        geometry=gpd.points_from_xy(lamps.longitude, lamps.latitude),
        crs="EPSG:4326",
    ).to_crs(CRS)
    lamps["intensity_cd_assumed"] = lamps.power_w_assumed * 100.0 / (2.0 * np.pi)
    lamps.to_file(OUT / "Busan_streetlights.gpkg", layer="Busan_streetlights", driver="GPKG")
    print(f"Lamps with coordinates: {len(lamps):,}; {lamps.lamp_type.value_counts().to_dict()}", flush=True)
    return lamps


def sample_lux(geometries: np.ndarray, tree: cKDTree, lamps: gpd.GeoDataFrame):
    lengths = shapely.length(geometries)
    counts = np.maximum(2, np.ceil(lengths / SAMPLE_SPACING_M).astype(int) + 1)
    index = np.repeat(np.arange(len(geometries)), counts)
    starts = np.repeat(np.cumsum(counts) - counts, counts)
    fractions = (np.arange(len(index)) - starts) / (counts[index] - 1)
    points = shapely.line_interpolate_point(geometries[index], fractions, normalized=True)
    coords = shapely.get_coordinates(points)
    distances, ids = tree.query(coords, k=MAX_LAMPS_PER_SAMPLE, distance_upper_bound=LAMP_SEARCH_M)
    valid = ids < len(lamps)
    safe_ids = np.where(valid, ids, 0)
    heights = lamps.height_m_assumed.to_numpy()[safe_ids]
    intensity = lamps.intensity_cd_assumed.to_numpy()[safe_ids]
    contributions = intensity * heights / np.power(heights * heights + distances * distances, 1.5)
    lux = np.where(valid, contributions, 0.0).sum(axis=1)
    return lux, counts


def build_lighting(edges: gpd.GeoDataFrame, lamps: gpd.GeoDataFrame) -> None:
    coords = np.column_stack([lamps.geometry.x.to_numpy(), lamps.geometry.y.to_numpy()])
    tree = cKDTree(coords)
    mean_lux = np.zeros(len(edges))
    min_lux = np.zeros(len(edges))
    pct_unlit = np.zeros(len(edges))
    directional = []
    for start in range(0, len(edges), 2000):
        block = edges.iloc[start:start + 2000]
        lux, counts = sample_lux(block.geometry.to_numpy(), tree, lamps)
        offsets = np.cumsum(counts) - counts
        for i, (offset, count) in enumerate(zip(offsets, counts)):
            values = lux[offset:offset + count]
            pos = start + i
            mean_lux[pos] = values.mean()
            min_lux[pos] = values.min()
            pct_unlit[pos] = 100.0 * np.mean(values < 5.0)
            edge = block.iloc[i]
            for u, v, value in ((edge.u, edge.v, values[0]), (edge.v, edge.u, values[-1])):
                directional.append((int(u), int(v), float(value), float(value)))
        if start % 20000 == 0:
            print(f"Lighting: {min(start + len(block), len(edges)):,}/{len(edges):,} edges", flush=True)
    illuminated = edges.copy()
    illuminated["mean_lux"] = mean_lux
    illuminated["min_lux"] = min_lux
    illuminated["pct_unlit"] = pct_unlit
    illuminated.to_file(
        OUT / "Busan_edges_illuminated_continuous.gpkg",
        layer="Busan_edges_illuminated_continuous", driver="GPKG",
    )
    pd.DataFrame(directional, columns=[
        "current_node_id", "target_node_id", "visibility_mean_lux", "visibility_min_lux"
    ]).to_csv(OUT / "Busan_directional_lighting_lookup.csv", index=False)
    print(f"Estimated lux: median {np.median(mean_lux):.2f}; edges <5 lux: {np.mean(mean_lux < 5):.1%}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path, help="Extracted PedSim_data_busan_v1 directory")
    args = parser.parse_args()
    road_path, citywide_path = source_files(args.bundle)
    OUT.mkdir(parents=True, exist_ok=True)
    _, edges = build_network(road_path)
    lamps = build_lamps(args.bundle, citywide_path)
    build_lighting(edges, lamps)


if __name__ == "__main__":
    main()
