"""Estimate Liverpool edge visibility from full building footprints.

This independent implementation is needed because the version of cityImage available
with this checkout does not provide street_isovists. It produces the minimum radial
visibility area used by the night model, not the other cityImage isovist measures.
Observer points inside buildings are omitted, rather than treated as observations.
"""
import argparse
import csv
import math
import time
from pathlib import Path

import geopandas as gpd
import numpy as np
import shapely
from shapely.geometry import LineString, Point
from shapely.strtree import STRtree

ROOT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--limit', type=int, default=0)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--spacing', type=float, default=20)
    parser.add_argument('--rays', type=int, default=64)
    parser.add_argument('--distance', type=float, default=100)
    args = parser.parse_args()
    start = time.monotonic()
    edges = gpd.read_file(ROOT / 'src/main/resources/Liverpool/Liverpool_edges.gpkg', columns=['edgeID'])
    buildings = gpd.read_file(ROOT / 'inputData/Liverpool/Liverpool_buildings.gpkg', columns=[])
    if edges.crs != buildings.crs or edges.crs.to_epsg() != 27700:
        raise ValueError('Inputs must share British National Grid (EPSG:27700)')
    if not edges.edgeID.is_unique:
        raise ValueError('edgeID values must be unique')
    buildings = buildings.geometry[buildings.geometry.notna() & ~buildings.geometry.is_empty]
    buildings = shapely.make_valid(buildings.to_numpy())
    tree = STRtree(buildings)
    print(f'Loaded {len(edges)} edges and {len(buildings)} buildings in {time.monotonic()-start:.1f}s', flush=True)
    angles = np.arange(args.rays) * (2 * math.pi / args.rays)
    dirs = np.column_stack((np.cos(angles), np.sin(angles)))
    area_factor = 0.5 * math.sin(2 * math.pi / args.rays)
    selected = edges.head(args.limit) if args.limit else edges
    args.output.parent.mkdir(parents=True, exist_ok=True)
    skipped = points = 0
    with args.output.open('w', newline='') as out:
        writer = csv.writer(out)
        writer.writerow(['edgeID', 'iso_area_min', 'observer_points', 'omitted_inside_building'])
        for number, (edge_id, geom) in enumerate(zip(selected.edgeID, selected.geometry), 1):
            areas = []
            omitted = 0
            if geom is not None and not geom.is_empty and geom.length > 0:
                # Midpoints of equal-length segments give at least one observer per edge.
                count = max(1, math.ceil(geom.length / args.spacing))
                for distance in (np.arange(count) + 0.5) * geom.length / count:
                    origin = shapely.line_interpolate_point(geom, distance)
                    xy = np.array([origin.x, origin.y])
                    if len(tree.query(origin, predicate='intersects')):
                        omitted += 1
                        continue
                    ends = xy + args.distance * dirs
                    rays = shapely.linestrings(np.stack((np.broadcast_to(xy, ends.shape), ends), axis=1))
                    pairs = tree.query(rays, predicate='intersects')
                    radii = np.full(args.rays, args.distance)
                    if pairs.shape[1]:
                        hits = shapely.intersection(rays[pairs[0]], buildings[pairs[1]])
                        distances = shapely.distance(origin, hits)
                        np.minimum.at(radii, pairs[0], distances)
                    areas.append(area_factor * np.sum(radii * np.roll(radii, -1)))
                points += len(areas)
            if areas:
                writer.writerow([int(edge_id), f'{min(areas):.3f}', len(areas), omitted])
            else:
                skipped += 1
            if number % 1000 == 0:
                out.flush()
                print(f'{number}/{len(selected)} edges, {points} observers, {skipped} without observations, {time.monotonic()-start:.0f}s', flush=True)
    print(f'Finished: {len(selected)} edges, {points} observers, {skipped} without observations, {time.monotonic()-start:.0f}s', flush=True)


if __name__ == '__main__':
    main()
