#!/usr/bin/env python
"""Assign the origins and destinations of a layer of GPS tracks to the nodes of a rebuilt network.

The tracks refer to origins and destinations by nodeID, and the nodeIDs change when a network is rebuilt.
Each end of a track is assigned to the node closest to the first point of the track that lies within
--tolerance of a node, moving inwards from that end. A track that starts outside the network is thus
assigned to the node from which it enters it. When no point lies within the tolerance, the closest node is
used and the track is listed.

The following columns are added, for origins and destinations:
- <column>_old: the previous nodeID;
- <column>_snap_m: the distance from the assigned node;
- <column>_outside_m: the length of the track outside the network.

    python pipeline/core/remap_track_nodes.py --city London \
        --tracks ../PedSimCity-observed/london_gpsies/data/London_GPSIES_tracks.gpkg
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import geopandas as gpd
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import paths  # noqa: E402


def remap(tracks: gpd.GeoDataFrame, nodes: gpd.GeoDataFrame, origin: str, destination: str,
          tolerance: float) -> gpd.GeoDataFrame:
    nodes = nodes.to_crs(tracks.crs)
    tree = cKDTree(np.column_stack([nodes.geometry.x, nodes.geometry.y]))
    ids = nodes["nodeID"].to_numpy()
    out = tracks.copy()
    for column, reverse in ((origin, False), (destination, True)):
        chosen, snapped, outside = [], [], []
        for line in tracks.geometry:
            coords = np.array(line.coords)[:, :2]
            if reverse:
                coords = coords[::-1]
            distance, index = tree.query(coords)
            inside = np.flatnonzero(distance <= tolerance)
            k = inside[0] if len(inside) else 0
            chosen.append(ids[index[k]])
            snapped.append(distance[k])
            steps = np.hypot(*np.diff(coords[: k + 1], axis=0).T) if k else np.array([0.0])
            outside.append(float(steps.sum()))
        out[f"{column}_old"] = tracks[column]
        out[column] = np.array(chosen).astype(int)
        out[f"{column}_snap_m"] = np.round(snapped, 1)
        out[f"{column}_outside_m"] = np.round(outside, 1)
    walked_in = out[(out[f"{origin}_outside_m"] > 0) | (out[f"{destination}_outside_m"] > 0)]
    print(f"{len(walked_in)} tracks start or end outside the network and take the node they enter by")
    far = out[(out[f"{origin}_snap_m"] > tolerance) | (out[f"{destination}_snap_m"] > tolerance)]
    print(f"{len(out)} tracks; snap median {np.median(out[f'{origin}_snap_m']):.1f} m (origin), "
          f"{np.median(out[f'{destination}_snap_m']):.1f} m (destination); "
          f"{len(far)} beyond {tolerance:.0f} m")
    if len(far):
        print(far[[c for c in ("uniqueID", "name", f"{origin}_snap_m", f"{destination}_snap_m")
                   if c in far.columns]].to_string(index=False))
    if len(walked_in):
        print(walked_in[[c for c in ("uniqueID", "name", f"{origin}_outside_m",
                                     f"{destination}_outside_m") if c in walked_in.columns]]
              .to_string(index=False))
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True)
    parser.add_argument("--tracks", type=Path, required=True, help="the track layer (GeoPackage)")
    parser.add_argument("--nodes", type=Path, default=None,
                        help="the rebuilt nodes (default resources/<City>/<City>_nodes.gpkg)")
    parser.add_argument("--origin", default="origin")
    parser.add_argument("--destination", default="destinatio")
    parser.add_argument("--tolerance", type=float, default=25.0)
    parser.add_argument("--out", type=Path, default=None, help="default: overwrite --tracks")
    args = parser.parse_args(argv)

    nodes = gpd.read_file(
        args.nodes or paths.resources_dir(args.city) / f"{args.city}_nodes.gpkg")
    tracks = gpd.read_file(args.tracks)
    out = remap(tracks, nodes, args.origin, args.destination, args.tolerance)
    target = args.out or args.tracks
    Path(target).unlink(missing_ok=True)
    out.to_file(target, driver="GPKG", layer=Path(target).stem)
    print(f"written {target}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
