"""Functions to associate the street segments with the barriers of the city.

The water, railway and road barriers are obtained with cityImage; the park barriers are created here. The
barriers along or around each street segment are then identified and stored as lists of barrierIDs:
- a_rivers: water barriers along the segment;
- w_parks: parks that the segment enters;
- p_barr, n_barr: positive (water, parks) and negative (railways, main roads) barriers.

The edges GeoDataFrame needs an edgeID; the barriers GeoDataFrame needs a barrierID and a barrier_type.
Several rows can share the same barrierID. Both should be projected, in metres.
"""

from __future__ import annotations

from typing import Any

import geopandas as gpd
import numpy as np
import pandas as pd
import shapely


# maximum distance between the water and a segment along it (m)
ALONG_WATER_M = 100.0
# OSM highway values that indicate a path
PATHS = ("footway", "path", "cycleway", "steps", "track", "bridleway", "corridor")
# minimum area of a park to be considered a barrier (m2)
PARK_MIN_M2 = 100_000.0
# gaps and holes of a park narrower than twice this value are closed (m)
_PARK_GAP = 10.0
# distance between the points considered along a barrier (m)
_STEP = 5.0
# minimum length of a barrier for which a segment has to be the first one, or half of the length of the
# segment when this is shorter than twice the value (m)
_FACING = 10.0
# distance from the shore beyond which a segment above the water is a bridge or a pier (m)
_OFF_SHORE = 10.0
# maximum distance between the bank of a river and its axis (m)
_BANK_TO_AXIS = 300.0
# maximum distance from which a part of a bank without a visible axis takes the axis of the adjacent part (m)
_NEXT_STRETCH = 100.0


def park_barriers(parks_gdf: gpd.GeoDataFrame, min_area: float = PARK_MIN_M2) -> gpd.GeoDataFrame:
    """The function creates a barrier from the outline of each large park. Adjacent parks are not merged. Holes
    wider than 20 m (e.g. ponds) are part of the outline, whereas narrower ones are closed.

    Parameters
    ----------
    parks_gdf: Polygon GeoDataFrame
        The parks (leisure = park) from OSM.
    min_area: float
        Minimum area, in square metres, for a park to be considered a barrier.

    Returns
    -------
    park_barriers: LineString GeoDataFrame
        The park barriers GeoDataFrame.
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
    """The function merges the two banks of a river, or canal, into one barrier. cityImage returns the banks as
    separate barriers, but an agent that has reached the river does not need to reach its other bank too.
    Rivers are divided at the confluences: with one barrier for the entire river, an agent may be directed
    towards a point of the river behind them.

    Each part of the banks is assigned to the closest axis across the water, within 300 m; when there is
    none, to the axis of the adjacent part, within 100 m. Water bodies without an axis (lakes, sea) are not
    modified.

    Parameters
    ----------
    barriers_gdf: LineString GeoDataFrame
        The barriers GeoDataFrame.
    waterways_gdf: LineString GeoDataFrame
        The axes of rivers and canals from OSM.

    Returns
    -------
    barriers_gdf: LineString GeoDataFrame
        The updated barriers GeoDataFrame.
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
    # the axis is reached across the water, without crossing another bank
    reached = (distance <= 1.0) | ~_crosses(to_axis, pieces)
    nearest = (
        pd.DataFrame({"piece": piece_ix, "axis": axis_ix, "distance": distance})[reached]
        .sort_values(["distance", "axis"], kind="stable")
        .drop_duplicates("piece")
    )
    reach = np.full(len(pieces), -1)
    reach[nearest["piece"]] = nearest["axis"]
    reach = _with_neighbours(reach, middles, row)

    # one row per river section, followed by the remaining rows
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
    """The function identifies the water barriers along each street segment ("a_rivers") and the segments that
    cross the water ("bridge"). A segment is along the water when it is the first one from it (see
    first_streets). When the first segment is a path, the first road behind it is considered too, as an
    agent may not know the path.

    Parameters
    ----------
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    barriers_gdf: LineString GeoDataFrame
        The barriers GeoDataFrame.
    limit: float
        Maximum distance, in metres, between a segment and the water.
    water_surfaces: Polygon GeoSeries
        The water surfaces, used to identify the segments above the water (bridges, piers).

    Returns
    -------
    edges_gdf: LineString GeoDataFrame
        The updated street segments GeoDataFrame, indexed by edgeID.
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
    """The function identifies the segments that are paths and not part of a road. The column "streetClass" is
    used, where a sidewalk has the class of its road, or "highway" when "streetClass" is not available.

    Parameters
    ----------
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.

    Returns
    -------
    array of bool
        Whether each segment is a path.
    """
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
    """The function identifies the first street segment on each side of the barriers. From each point of a
    barrier, this is the closest segment within the limit; when two segments are equally close, the more
    parallel to the barrier is chosen.

    The segments that touch or cross the barrier, and those visible only across another barrier (e.g. on the
    opposite bank), are not considered.

    Parameters
    ----------
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    barriers_gdf: LineString GeoDataFrame
        The barriers GeoDataFrame.
    limit: float
        Maximum distance, in metres, between a segment and a barrier.
    leave_out: array of bool
        The segments to be ignored.
    paths: array of bool
        The segments that are paths. When the first segment is a path, the first one behind it that is
        not a path is included too.

    Returns
    -------
    Series
        The list of barrierIDs of each segment, indexed as edges_gdf.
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

    # exclude the segments that touch or cross the barrier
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
    """The function identifies the parks that each street segment enters ("w_parks"). Segments that only touch
    the park, lie in one of its holes, or run between two parks are not within a park.

    Parameters
    ----------
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    barriers_gdf: LineString GeoDataFrame
        The barriers GeoDataFrame.

    Returns
    -------
    edges_gdf: LineString GeoDataFrame
        The updated street segments GeoDataFrame.
    """
    edges_gdf = edges_gdf.copy()
    edges_gdf["w_parks"] = _crossing(edges_gdf.geometry, _park_areas(barriers_gdf))
    return edges_gdf


def barriers_along(
    edges_gdf: gpd.GeoDataFrame, barriers_gdf: gpd.GeoDataFrame, offset: float = 100
) -> pd.Series:
    """The function identifies the barriers along each street segment. A barrier is along a segment when it lies
    within the offset, does not touch or cross the segment, and no other segment stands between the two. The
    rows with the same barrierID are considered as one barrier.

    Parameters
    ----------
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    barriers_gdf: LineString GeoDataFrame
        The barriers GeoDataFrame.
    offset: float
        Maximum distance, in metres, between a segment and a barrier.

    Returns
    -------
    Series
        The list of barrierIDs of each segment, indexed as edges_gdf.
    """
    lines = edges_gdf.geometry.to_numpy()
    if barriers_gdf.empty or len(lines) == 0:
        return pd.Series([[] for _ in lines], index=edges_gdf.index, dtype=object)

    # quad_segs = 16 as in geometry.buffer(); shapely.buffer() uses 8 by default, less precise at the ends
    buffers = shapely.buffer(lines, offset, quad_segs=16)
    barrier_geometries = barriers_gdf.geometry.to_numpy()
    barrier_ids = barriers_gdf["barrierID"].to_numpy()

    # (segment, barrier) pairs within the offset, excluding barriers that touch or cross the segment
    line_ix, barrier_ix = barriers_gdf.sindex.query(buffers, predicate="intersects")
    meeting = shapely.intersects(lines[line_ix], barrier_geometries[barrier_ix])
    keep = _without_ids(line_ix, barrier_ix, meeting, barrier_ids)
    line_ix, barrier_ix = line_ix[keep], barrier_ix[keep]

    # line from the midpoint of the segment to the closest point of the barrier
    midpoints = shapely.line_interpolate_point(lines, 0.5, normalized=True)
    sight_lines = shapely.shortest_line(midpoints[line_ix], barrier_geometries[barrier_ix])

    # exclude the pairs with another segment in between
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
    """The function returns the axes of rivers and canals, without tunnels, divided at the confluences."""
    if waterways_gdf is None or waterways_gdf.empty:
        return np.array([])
    axes = waterways_gdf[waterways_gdf.geom_type.isin(["LineString", "MultiLineString"])]
    if "tunnel" in axes:
        axes = axes[axes["tunnel"].isna() | (axes["tunnel"] == "no")]
    if axes.empty:
        return np.array([])
    return shapely.get_parts(shapely.line_merge(shapely.union_all(axes.to_crs(crs).geometry.to_numpy())))


def _with_neighbours(reach: np.ndarray, middles: np.ndarray, row: np.ndarray) -> np.ndarray:
    """The function assigns the parts of the banks without an axis (-1) to the axis of the closest part of the
    same row, within _NEXT_STRETCH.
    """
    reach, has = reach.copy(), reach >= 0
    for r in np.intersect1d(row[has], row[~has]):
        known, unknown = np.flatnonzero(has & (row == r)), np.flatnonzero(~has & (row == r))
        ix, nearest = shapely.STRtree(middles[known]).query_nearest(
            middles[unknown], max_distance=_NEXT_STRETCH, all_matches=False)
        reach[unknown[ix]] = reach[known[nearest]]
    return reach


def _nearest_on_each_side(seen: pd.DataFrame) -> pd.DataFrame:
    """The function selects, for each part of the barriers, the closest segment on each side; the more parallel
    one when two are equally close.
    """
    nearest = seen.groupby(["piece", "left"])["distance"].transform("min")
    return (
        seen[seen["distance"] <= nearest + 0.01]
        .sort_values(["piece", "left", "angle", "street"])
        .drop_duplicates(["piece", "left"])
    )


def _over_water(lines: np.ndarray, water_surfaces: gpd.GeoSeries | None) -> np.ndarray:
    """The function identifies the lines above the water: those with at least two of the points at 25%, 50% and
    75% of their length on a water surface.
    """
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
    """The function divides the lines at their vertices, and at least every step metres. It returns the parts and
    the position of the geometry each part comes from.
    """
    parts, part_of = shapely.get_parts(geometries, return_index=True)
    coordinates, line = shapely.get_coordinates(shapely.segmentize(parts, step), return_index=True)
    same = line[:-1] == line[1:]
    pieces = shapely.linestrings(np.stack([coordinates[:-1][same], coordinates[1:][same]], axis=1))
    long_enough = shapely.length(pieces) > 0
    return pieces[long_enough], part_of[line[:-1][same]][long_enough]


def _crosses(views: np.ndarray, pieces: np.ndarray) -> np.ndarray:
    """The function identifies the views that cross one of the pieces, other than the one they start from."""
    ends = shapely.get_coordinates(views).reshape(-1, 2, 2)
    length = np.maximum(np.hypot(*(ends[:, 1] - ends[:, 0]).T), 1e-9)
    # the views start from a piece: move the first point slightly forward
    ends[:, 0] += (ends[:, 1] - ends[:, 0]) * np.minimum(0.5, 0.5 / length)[:, None]
    crossing = np.zeros(len(views), dtype=bool)
    crossing[shapely.STRtree(pieces).query(shapely.linestrings(ends), predicate="intersects")[0]] = True
    return crossing


def _direction(lines: np.ndarray) -> np.ndarray:
    """The function returns the unit vector from the start to the end of each line."""
    coordinates, line = shapely.get_coordinates(lines, return_index=True)
    first = np.searchsorted(line, np.arange(len(lines)))
    last = np.append(first[1:], len(line)) - 1
    vector = coordinates[last] - coordinates[first]
    return vector / np.maximum(np.hypot(*vector.T), 1e-9)[:, None]


def _park_areas(barriers_gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """The function converts the outlines of the parks into polygons. Inner rings are holes; an outline that is
    not closed, as clipped by the study area, does not generate a polygon.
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
    """The function returns, for each line, the barriers that intersect it. A barrier that touches the line with
    any of its rows is excluded.
    """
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
    """The function returns which (line, barrier) pairs to keep, excluding the barriers with at least one flagged
    row for that line.
    """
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
    """The function returns the list of barrierIDs of each line, without duplicates."""
    result: list[list[int]] = [[] for _ in range(n_lines)]
    ids = barrier_ids.tolist()
    order = np.lexsort((barrier_ix, line_ix))
    for line, barrier in zip(line_ix[order], barrier_ix[order], strict=True):
        if ids[barrier] not in result[line]:
            result[line].append(ids[barrier])
    return result
