"""Barriers on the streets: which rivers, parks, railways and main roads each street has beside it.

cityImage gives the water, railways and main roads of a city (``barriers_from_osm``); the simulation
needs them on the streets it walks. The park barriers are built here.

- ``park_barriers``: the outline of each large park of OSM.
- ``one_barrier_per_reach``: the two banks of a river, from one confluence to the next, as one barrier.
- ``along_water``: ``a_rivers``, the water a street is along, and ``bridge``, whether it crosses water.
- ``first_streets``: the first street on each side of a barrier.
- ``along_within_parks``: ``w_parks``, the parks a street is in.
- ``barriers_along``: the barriers along every street.

Edges have an ``edgeID``; barriers have a ``barrierID`` (a barrier can have several rows) and a
``barrier_type``. Both are in one CRS, in metres.
"""

from __future__ import annotations

from typing import Any

import geopandas as gpd
import numpy as np
import pandas as pd
import shapely


# Metres: how far from the water the first street can be and still be along it.
ALONG_WATER_M = 100.0
# The ways of OSM (``highway``) that are not a street of their own, unless they are the sidewalk of one.
PATHS = ("footway", "path", "cycleway", "steps", "track", "bridleway", "corridor")
# Square metres: a smaller park is no barrier.
PARK_MIN_M2 = 100_000.0
# Metres: a gap or a hole of a park narrower than twice this is closed.
_PARK_GAP = 10.0
# Metres: the water's edge is looked at from a point every so often.
_STEP = 5.0
# Metres: a street is the first one when it is for at least this much of the water's edge, or for half
# its own length if it is shorter than twice that.
_FACING = 10.0
# Metres: a street this far from the shore, over a water surface, is on a bridge or a pier.
_OFF_SHORE = 10.0
# Metres: how far from its axis the bank of a river can be.
_BANK_TO_AXIS = 300.0
# Metres: how far along the same water's edge a stretch no axis is seen from (behind a bend, a pier)
# takes the reach of the next one.
_NEXT_STRETCH = 100.0


def park_barriers(parks_gdf: gpd.GeoDataFrame, min_area: float = PARK_MIN_M2) -> gpd.GeoDataFrame:
    """One barrier (``barrier_type`` ``park``) for each park of at least ``min_area``: its outline.

    ``parks_gdf`` are OSM's ``leisure=park`` features, in metres. Parks are never merged, however near. A
    hole wider than 20 m (an enclave, a pond) is part of the outline; a narrower one is closed.
    """
    parks = parks_gdf.geometry[parks_gdf.geometry.area >= min_area]
    closed = parks.buffer(_PARK_GAP).buffer(-_PARK_GAP)
    outlines = closed[~closed.is_empty].boundary
    return gpd.GeoDataFrame(
        {"barrier_type": pd.Series("park", index=range(len(outlines)), dtype="object")},
        geometry=outlines.to_numpy(),
        crs=parks_gdf.crs,
    )


def one_barrier_per_reach(
    barriers_gdf: gpd.GeoDataFrame, waterways_gdf: gpd.GeoDataFrame | None
) -> gpd.GeoDataFrame:
    """The barriers with the two banks of each reach of a river or canal in one row.

    cityImage gives the banks as different barriers, often in several pieces. For who walks they are one
    river: having reached it, one does not have to reach its other bank too. A reach goes from one
    confluence to the next of the ``waterways_gdf`` (OSM's axes): the whole river as one barrier would
    draw an agent to its nearest point, which may be behind them.

    Each stretch of the water's edge goes to the reach it runs on, or whose axis is nearest over water,
    within 300 m; a stretch with none, to that of the same edge within 100 m. Water with no axis (a lake,
    the sea) keeps its rows.
    """
    water = barriers_gdf["barrier_type"] == "water"
    axes = _reaches(waterways_gdf, barriers_gdf.crs)
    if len(axes) == 0 or not water.any():
        return barriers_gdf.reset_index(drop=True)

    pieces, row = _pieces(barriers_gdf.geometry[water].to_numpy(), 4 * _STEP)
    middles = shapely.line_interpolate_point(pieces, 0.5, normalized=True)
    piece_ix, axis_ix = shapely.STRtree(axes).query(
        middles, predicate="dwithin", distance=_BANK_TO_AXIS)
    to_axis = shapely.shortest_line(middles[piece_ix], axes[axis_ix])
    distance = shapely.length(to_axis)
    # Over water: no other water's edge between the two, the axis itself being one where it is on land.
    reached = (distance <= 1.0) | ~_crosses(to_axis, pieces)
    nearest = (
        pd.DataFrame({"piece": piece_ix, "axis": axis_ix, "distance": distance})[reached]
        .sort_values(["distance", "axis"], kind="stable")
        .drop_duplicates("piece")
    )
    reach = np.full(len(pieces), -1)
    reach[nearest["piece"]] = nearest["axis"]
    reach = _with_neighbours(reach, middles, row)

    # The reaches first, then what is left of each of the other rows.
    keys = pd.DataFrame({"alone": reach < 0, "key": np.where(reach < 0, row, reach)})
    members = list(keys.groupby(["alone", "key"]).indices.values())
    merged = barriers_gdf[water].iloc[[row[m[0]] for m in members]].copy()
    merged[merged.geometry.name] = [
        shapely.simplify(shapely.line_merge(shapely.union_all(pieces[m])), 0.01) for m in members]
    return pd.concat([barriers_gdf[~water], merged], ignore_index=True)


def along_water(
    edges_gdf: gpd.GeoDataFrame,
    barriers_gdf: gpd.GeoDataFrame,
    limit: float = ALONG_WATER_M,
    water_surfaces: gpd.GeoSeries | None = None,
) -> gpd.GeoDataFrame:
    """Add ``a_rivers``, the water barriers each street is along: those it is the first street from
    (``first_streets``), within ``limit``, and ``bridge``, true for a street crossing water or, given the
    ``water_surfaces`` (polygons), over it. The edges come back indexed by ``edgeID``.

    Behind a path (``is_path``) the first road is along the water too: an agent may not know the path.
    """
    edges_gdf = edges_gdf.set_index("edgeID", drop=False)
    edges_gdf.index.name = None
    water = barriers_gdf[barriers_gdf["barrier_type"] == "water"]
    over = _over_water(edges_gdf.geometry.to_numpy(), water_surfaces)
    crossing = np.array([len(ids) > 0 for ids in _crossing(edges_gdf.geometry, water)], dtype=bool)
    edges_gdf["bridge"] = crossing | over
    edges_gdf["a_rivers"] = first_streets(
        edges_gdf, water, limit, leave_out=over, paths=is_path(edges_gdf))
    return edges_gdf


def is_path(edges_gdf: gpd.GeoDataFrame) -> np.ndarray:
    """Which edges are paths and no part of a road: by ``streetClass``, the class of the road for a sidewalk
    (``street_classes``), or by ``highway``."""
    column = next((c for c in ("streetClass", "highway") if c in edges_gdf), None)
    if column is None:
        return np.zeros(len(edges_gdf), dtype=bool)
    return edges_gdf[column].isin(PATHS).to_numpy()


def first_streets(
    edges_gdf: gpd.GeoDataFrame,
    barriers_gdf: gpd.GeoDataFrame,
    limit: float,
    leave_out: np.ndarray | None = None,
    paths: np.ndarray | None = None,
) -> pd.Series:
    """The IDs of the barriers each street is the first one from, as a Series indexed like
    ``edges_gdf``.

    From every point of a barrier, the first street is the nearest within ``limit`` on each side; of
    two as near, the one more parallel to the barrier, so that a street ending on a riverside road is
    not taken with it. Streets seen across another barrier of ``barriers_gdf`` (the opposite bank), or
    in ``leave_out``, are not considered, nor is a street for a barrier it touches or crosses. Where the
    first street is one of the ``paths``, the first of the others behind it counts as well.
    """
    result: list[list[int]] = [[] for _ in range(len(edges_gdf))]
    lines = edges_gdf.geometry.to_numpy()
    if barriers_gdf.empty or len(lines) == 0:
        return pd.Series(result, index=edges_gdf.index, dtype=object)
    pieces, row = _pieces(barriers_gdf.geometry.to_numpy(), _STEP)
    ids = barriers_gdf["barrierID"].to_numpy()

    middles = shapely.line_interpolate_point(pieces, 0.5, normalized=True)
    streets = np.arange(len(lines)) if leave_out is None else np.flatnonzero(~leave_out)
    piece_ix, street_ix = shapely.STRtree(lines[streets]).query(
        middles, predicate="dwithin", distance=limit)
    street_ix = streets[street_ix]

    # Without the streets that meet the barrier they are seen from.
    line_ix, met_ix = shapely.STRtree(pieces).query(lines, predicate="intersects")
    meeting = set(zip(line_ix.tolist(), ids[row[met_ix]].tolist(), strict=True))
    meets = [pair in meeting
             for pair in zip(street_ix.tolist(), ids[row[piece_ix]].tolist(), strict=True)]
    keep = ~np.array(meets, dtype=bool)
    piece_ix, street_ix = piece_ix[keep], street_ix[keep]

    views = shapely.shortest_line(middles[piece_ix], lines[street_ix])
    clear = ~_crosses(views, pieces)
    piece_ix, street_ix, views = piece_ix[clear], street_ix[clear], views[clear]
    if len(views) == 0:
        return pd.Series(result, index=edges_gdf.index, dtype=object)

    view, edge, street = (_direction(g) for g in (views, pieces[piece_ix], lines[street_ix]))
    seen = pd.DataFrame({
        "piece": piece_ix,
        "left": edge[:, 0] * view[:, 1] - edge[:, 1] * view[:, 0] > 0,
        "distance": shapely.length(views),
        "angle": np.abs(edge[:, 0] * street[:, 1] - edge[:, 1] * street[:, 0]).round(6),
        "street": street_ix,
        "barrier": ids[row[piece_ix]],
        "row": row[piece_ix],
        "metres": shapely.length(pieces)[piece_ix],
    })
    first = _nearest_on_each_side(seen)
    if paths is not None:
        first = pd.concat([first, _nearest_on_each_side(seen[~paths[seen["street"]]])])
        first = first.drop_duplicates(["piece", "left", "street"])
    facing = first.groupby(["street", "barrier"], as_index=False).agg(
        metres=("metres", "sum"), row=("row", "min"))
    enough = np.minimum(_FACING, shapely.length(lines[facing["street"]]) / 2)
    facing = facing[facing["metres"] >= enough].sort_values(["street", "row"])
    for street_position, barrier in zip(facing["street"], facing["barrier"].tolist(), strict=True):
        result[street_position].append(barrier)
    return pd.Series(result, index=edges_gdf.index, dtype=object)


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


def _reaches(waterways_gdf: gpd.GeoDataFrame | None, crs: Any) -> np.ndarray:
    """The axes above ground of ``waterways_gdf`` as lines from one confluence, or end, to the next."""
    if waterways_gdf is None or waterways_gdf.empty:
        return np.array([])
    axes = waterways_gdf[waterways_gdf.geom_type.isin(["LineString", "MultiLineString"])]
    if "tunnel" in axes:
        axes = axes[axes["tunnel"].isna() | (axes["tunnel"] == "no")]
    if axes.empty:
        return np.array([])
    return shapely.get_parts(shapely.line_merge(shapely.union_all(axes.to_crs(crs).geometry.to_numpy())))


def _with_neighbours(reach: np.ndarray, middles: np.ndarray, row: np.ndarray) -> np.ndarray:
    """``reach`` with the pieces that have none (-1) taking that of the nearest piece of their ``row``
    within ``_NEXT_STRETCH``."""
    reach, has = reach.copy(), reach >= 0
    for r in np.intersect1d(row[has], row[~has]):
        known, unknown = np.flatnonzero(has & (row == r)), np.flatnonzero(~has & (row == r))
        ix, nearest = shapely.STRtree(middles[known]).query_nearest(
            middles[unknown], max_distance=_NEXT_STRETCH, all_matches=False)
        reach[unknown[ix]] = reach[known[nearest]]
    return reach


def _nearest_on_each_side(seen: pd.DataFrame) -> pd.DataFrame:
    """Of the streets ``seen`` from each piece, the nearest on each side; the more parallel of two."""
    nearest = seen.groupby(["piece", "left"])["distance"].transform("min")
    return (
        seen[seen["distance"] <= nearest + 0.01]
        .sort_values(["piece", "left", "angle", "street"])
        .drop_duplicates(["piece", "left"])
    )


def _over_water(lines: np.ndarray, water_surfaces: gpd.GeoSeries | None) -> np.ndarray:
    """Which lines run over water, off the shore: at two of the points at a quarter, half and three
    quarters of their length."""
    over = np.zeros(len(lines), dtype=int)
    if water_surfaces is None or len(water_surfaces) == 0:
        return over > 1
    inner = shapely.buffer(water_surfaces.to_numpy(), -_OFF_SHORE)
    tree = shapely.STRtree(inner[~shapely.is_empty(inner)])
    for share in (0.25, 0.5, 0.75):
        points = shapely.line_interpolate_point(lines, share, normalized=True)
        over[np.unique(tree.query(points, predicate="intersects")[0])] += 1
    return over > 1


def _pieces(geometries: np.ndarray, step: float) -> tuple[np.ndarray, np.ndarray]:
    """The lines cut at their vertices and at least every ``step``, and the geometry each comes from."""
    parts, part_of = shapely.get_parts(geometries, return_index=True)
    coordinates, line = shapely.get_coordinates(shapely.segmentize(parts, step), return_index=True)
    same = line[:-1] == line[1:]
    pieces = shapely.linestrings(np.stack([coordinates[:-1][same], coordinates[1:][same]], axis=1))
    long_enough = shapely.length(pieces) > 0
    return pieces[long_enough], part_of[line[:-1][same]][long_enough]


def _crosses(views: np.ndarray, pieces: np.ndarray) -> np.ndarray:
    """Which ``views``, lines leaving a piece, meet another of the ``pieces`` on their way."""
    ends = shapely.get_coordinates(views).reshape(-1, 2, 2)
    length = np.maximum(np.hypot(*(ends[:, 1] - ends[:, 0]).T), 1e-9)
    # They start on a piece: from a step further on.
    ends[:, 0] += (ends[:, 1] - ends[:, 0]) * np.minimum(0.5, 0.5 / length)[:, None]
    crossing = np.zeros(len(views), dtype=bool)
    crossing[shapely.STRtree(pieces).query(shapely.linestrings(ends), predicate="intersects")[0]] = True
    return crossing


def _direction(lines: np.ndarray) -> np.ndarray:
    """The unit vectors from the start to the end of ``lines``."""
    coordinates, line = shapely.get_coordinates(lines, return_index=True)
    first = np.searchsorted(line, np.arange(len(lines)))
    last = np.append(first[1:], len(line)) - 1
    vector = coordinates[last] - coordinates[first]
    return vector / np.maximum(np.hypot(*vector.T), 1e-9)[:, None]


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
