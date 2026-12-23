"""Barriers on the streets: which rivers, parks, railways and main roads each street has beside it.

cityImage gives the barriers of a city (``barriers_from_osm``) and which of them separate its parts
(``structuring_barriers``); the simulation needs them on the streets it walks. These functions come
from cityImage 3.3.0 (``barriers``), where they are deprecated: assigning barriers to streets is
PedSimCity's.

- ``along_water``: ``a_rivers``, the water along a street, and ``bridge``, whether it crosses water.
- ``along_within_parks``: ``w_parks``, the parks a street is in.
- ``barriers_along``: the barriers along every street.
- ``assign_structuring_barriers``: ``sep_barr``, whether a street crosses a barrier that separates
  the parts of the city.

Edges have an ``edgeID``; barriers have a ``barrierID`` (a barrier can have several rows) and a
``barrier_type``. Both are in one CRS, in metres.
"""

from __future__ import annotations

from typing import Any

import cityImage as ci
import geopandas as gpd
import numpy as np
import pandas as pd
import shapely


def along_water(edges_gdf: gpd.GeoDataFrame, barriers_gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """Add ``a_rivers``, the water barriers within 200 m along each street (see
    ``barriers_along``, which leaves out the water the street crosses), and ``bridge``, true for a
    street crossing water. The edges come back indexed by ``edgeID``."""
    edges_gdf = edges_gdf.set_index("edgeID", drop=False)
    edges_gdf.index.name = None
    water = barriers_gdf[barriers_gdf["barrier_type"] == "water"]
    edges_gdf["bridge"] = [len(ids) > 0 for ids in _crossing(edges_gdf.geometry, water)]
    edges_gdf["a_rivers"] = barriers_along(edges_gdf, water, offset=200)
    return edges_gdf


def along_within_parks(
    edges_gdf: gpd.GeoDataFrame, barriers_gdf: gpd.GeoDataFrame
) -> gpd.GeoDataFrame:
    """Add ``w_parks``: the parks whose area each street enters, not those it only touches.

    A park's area is rebuilt from its own outline, so a street in a hole of a park (an enclave, a
    pond) is not within it, and a street between two parks is within neither.
    """
    edges_gdf = edges_gdf.copy()
    edges_gdf["w_parks"] = _crossing(edges_gdf.geometry, _park_areas(barriers_gdf))
    return edges_gdf


def assign_structuring_barriers(
    edges_gdf: gpd.GeoDataFrame, barriers_gdf: gpd.GeoDataFrame
) -> gpd.GeoDataFrame:
    """Add boolean ``sep_barr``: whether a street crosses a structuring barrier (water, railway or
    major road; not a park)."""
    edges_gdf = edges_gdf.copy()
    crossing = _crossing(edges_gdf.geometry, ci.structuring_barriers(barriers_gdf))
    edges_gdf["sep_barr"] = [len(ids) > 0 for ids in crossing]
    return edges_gdf


def barriers_along(
    edges_gdf: gpd.GeoDataFrame, barriers_gdf: gpd.GeoDataFrame, offset: float = 100
) -> pd.Series:
    """The IDs of the barriers along each street, as a Series indexed like ``edges_gdf``.

    A barrier is along a street when it comes within ``offset`` of it without touching or crossing
    it, and the straight line from the street's midpoint to the nearest point of the barrier crosses
    no other street near this one (one whose bounding box meets the street's ``offset`` buffer's). A
    barrier of several rows is judged as one: it is left out when any row meets the street, and
    listed once, where its first row is.
    """
    lines = edges_gdf.geometry.to_numpy()
    if barriers_gdf.empty or len(lines) == 0:
        return pd.Series([[] for _ in lines], index=edges_gdf.index, dtype=object)

    # 16 segments per quarter circle, as geometry.buffer(): shapely.buffer() defaults to 8, whose
    # coarser ends leave out a barrier a few centimetres inside the offset.
    buffers = shapely.buffer(lines, offset, quad_segs=16)
    barrier_geometries = barriers_gdf.geometry.to_numpy()
    barrier_ids = barriers_gdf["barrierID"].to_numpy()

    # Every (street, barrier) pair within offset, without the barriers that touch or cross the street.
    line_ix, barrier_ix = barriers_gdf.sindex.query(buffers, predicate="intersects")
    meeting = shapely.intersects(lines[line_ix], barrier_geometries[barrier_ix])
    keep = _without_ids(line_ix, barrier_ix, meeting, barrier_ids)
    line_ix, barrier_ix = line_ix[keep], barrier_ix[keep]

    # The sight line from the street's midpoint to the barrier's nearest point.
    midpoints = shapely.line_interpolate_point(lines, 0.5, normalized=True)
    sight_lines = shapely.shortest_line(midpoints[line_ix], barrier_geometries[barrier_ix])

    # A pair is blocked by another street crossing its sight line, among the streets whose bounding
    # box meets that of the street's buffer.
    pair_ix, blocker_ix = edges_gdf.sindex.query(sight_lines, predicate="intersects")
    not_itself = blocker_ix != line_ix[pair_ix]
    pair_ix, blocker_ix = pair_ix[not_itself], blocker_ix[not_itself]
    blocker = shapely.bounds(lines[blocker_ix])
    buffer = shapely.bounds(buffers)[line_ix[pair_ix]]
    near = (
        (blocker[:, 0] <= buffer[:, 2])
        & (blocker[:, 2] >= buffer[:, 0])
        & (blocker[:, 1] <= buffer[:, 3])
        & (blocker[:, 3] >= buffer[:, 1])
    )
    blocked = np.zeros(len(line_ix), dtype=bool)
    blocked[pair_ix[near]] = True

    ids = _ids_per_line(len(lines), line_ix[~blocked], barrier_ix[~blocked], barrier_ids)
    return pd.Series(ids, index=edges_gdf.index, dtype=object)


def _park_areas(barriers_gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """The parks of a barrier layer as polygons, with their ``barrierID``.

    Each park's area is built from its own outline (the rows of its ``barrierID``): an inner ring is
    a hole of it, another park never is. An outline that is not closed (clipped by a study area)
    bounds no area.
    """
    rings = barriers_gdf[barriers_gdf["barrier_type"] == "park"]
    ids: list[Any] = []
    areas: list[Any] = []
    for barrier_id, outline in rings.groupby("barrierID", sort=False).geometry:
        area = shapely.build_area(shapely.union_all(outline.to_numpy()))
        if not area.is_empty:
            ids.append(barrier_id)
            areas.append(area)
    return gpd.GeoDataFrame(
        {"barrierID": pd.Series(ids, dtype=rings["barrierID"].dtype)},
        geometry=gpd.GeoSeries(areas, crs=barriers_gdf.crs),
    )


def _crossing(lines: gpd.GeoSeries, barriers_gdf: gpd.GeoDataFrame) -> list[list[int]]:
    """For each line, the barriers it intersects, without those it only touches. A barrier with any
    row touching the line is left out, as are its other rows."""
    if barriers_gdf.empty or len(lines) == 0:
        return [[] for _ in range(len(lines))]
    line_geometries = lines.to_numpy()
    barrier_geometries = barriers_gdf.geometry.to_numpy()
    barrier_ids = barriers_gdf["barrierID"].to_numpy()
    line_ix, barrier_ix = barriers_gdf.sindex.query(line_geometries, predicate="intersects")
    touching = shapely.touches(line_geometries[line_ix], barrier_geometries[barrier_ix])
    keep = _without_ids(line_ix, barrier_ix, touching, barrier_ids)
    return _ids_per_line(len(line_geometries), line_ix[keep], barrier_ix[keep], barrier_ids)


def _without_ids(
    line_ix: np.ndarray, barrier_ix: np.ndarray, flagged: np.ndarray, barrier_ids: np.ndarray
) -> np.ndarray:
    """Which (line, barrier row) pairs to keep: not those of a barrier with any pair flagged for the
    line, so a barrier of several rows is judged as one."""
    flagged_ids = set(zip(line_ix[flagged], barrier_ids[barrier_ix[flagged]], strict=True))
    return np.array(
        [
            (line, barrier_ids[barrier]) not in flagged_ids
            for line, barrier in zip(line_ix, barrier_ix, strict=True)
        ],
        dtype=bool,
    )


def _ids_per_line(
    n_lines: int, line_ix: np.ndarray, barrier_ix: np.ndarray, barrier_ids: np.ndarray
) -> list[list[int]]:
    """Barrier IDs by line, as Python ints: each ID once, in the order of its first row."""
    result: list[list[int]] = [[] for _ in range(n_lines)]
    ids = barrier_ids.tolist()
    order = np.lexsort((barrier_ix, line_ix))
    for line, barrier in zip(line_ix[order], barrier_ix[order], strict=True):
        if ids[barrier] not in result[line]:
            result[line].append(ids[barrier])
    return result
