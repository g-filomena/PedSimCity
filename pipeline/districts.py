"""Districts on the pedestrian nodes: which district each node is in, and which nodes are gateways.

cityImage identifies the districts (Louvain on the dual graph of the drive network) and draws them
as polygons; the nodes of another network, the pedestrian one here, take their district from those
polygons. These functions come from cityImage (``regions``, master of 21 December 2026), where they
are to be deprecated: the pedestrian network and its districts are PedSimCity's.

- ``districts_to_nodes_from_polygons``: each node takes the district of the polygon it lies in, or
  else of the nearest one.
- ``amend_nodes_membership``: nodes of too-small districts, or cut off from the rest of theirs,
  join a neighbouring district.
- ``find_gateways``: a node joined by a street to a node of another district is a gateway.

Nodes are indexed by ``nodeID``; edges have ``u`` and ``v`` (node IDs).
"""

from __future__ import annotations

from typing import Any

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd

INVALID_DISTRICT = 999999


def _is_true(value: Any) -> bool:
    """Whether a barrier flag is set: True, 1 or "true"/"yes"/"1" (as read back from a file)."""
    if isinstance(value, str):
        return value.strip().lower() in {"true", "yes", "1"}
    return bool(value) if value is not None and not pd.isna(value) else False


def _flagged(gdf: gpd.GeoDataFrame, column: str) -> pd.Series:
    """The rows of ``gdf`` where the boolean ``column`` is set."""
    if column not in gdf.columns:
        raise KeyError(f"edges_gdf has no {column!r} column to leave barrier crossings out by")
    return gdf[column].map(_is_true).astype(bool)


def _nearest_district(points: gpd.GeoSeries, gdf: gpd.GeoDataFrame, column: str) -> np.ndarray:
    """For each point, the district (``column``) of the nearest row of ``gdf``: of several as
    near, the district most of them have, then the lowest."""
    point_pos, row_pos = gdf.sindex.nearest(points, return_all=True)
    districts = gdf[column].to_numpy()[row_pos]
    found = pd.DataFrame({"point": point_pos, "district": districts})
    counts = found.groupby(["point", "district"]).size().rename("n").reset_index()
    counts = counts.sort_values(["point", "n", "district"], ascending=[True, False, True])
    chosen = counts.drop_duplicates("point").set_index("point")["district"]
    return chosen.reindex(range(len(points))).to_numpy().astype(int)


def districts_to_nodes_from_polygons(
    nodes_gdf: gpd.GeoDataFrame,
    partitions_gdf: gpd.GeoDataFrame,
    column: str,
) -> gpd.GeoDataFrame:
    """Assign polygon-based district IDs to nodes: each node takes the district of the polygon it
    lies in, or else of the nearest. In several polygons, or as near to several, it takes the
    district most of them belong to, then the lowest."""
    nodes_gdf = nodes_gdf.copy()
    if partitions_gdf.empty:
        raise ValueError("Cannot assign districts from an empty GeoDataFrame of polygons")
    nodes_gdf[column] = _nearest_district(nodes_gdf.geometry, partitions_gdf, column)
    return nodes_gdf


def amend_nodes_membership(
    nodes_gdf: gpd.GeoDataFrame,
    edges_gdf: gpd.GeoDataFrame,
    column: str,
    min_size_district: int = 10,
    barrier_field: str | None = None,
) -> gpd.GeoDataFrame:
    """Amend node membership based on connectivity and minimum district size.

    Nodes of districts smaller than ``min_size_district``, or cut off from the rest of their
    district, are reassigned to a neighbouring district, pass after pass, until every node belongs
    to a valid one.

    ``barrier_field`` names a boolean column of ``edges_gdf`` (e.g. ``sep_barr``): the streets
    crossing a barrier do not hold a district together, and a node joins a district across one
    only when no other neighbour can take it.

    The network must be connected (cityImage's ``remove_disconnected_islands``): an island can
    never reach a valid district, so amending it could not finish.

    Raises
    ------
    ValueError
        If the network is not connected, if no district reaches ``min_size_district`` (a network
        smaller than it included), if a pass leaves invalid nodes and amends none, or if amending
        does not settle within one pass per node. None of these can finish.
    """
    nodes_gdf = nodes_gdf.copy()
    # Node look-ups below use .loc by nodeID, so index by nodeID regardless of the caller's index.
    nodes_gdf = nodes_gdf.set_index("nodeID", drop=False)
    nodes_gdf.index.name = None

    _require_connected(nodes_gdf, edges_gdf)
    stages = [edges_gdf]
    if barrier_field is not None:
        # First within the barriers; what is left joins a district across one.
        stages.insert(0, edges_gdf[~_flagged(edges_gdf, barrier_field)])

    nodes_gdf = _check_disconnected_districts(nodes_gdf, stages[0], column, min_size_district)
    if (nodes_gdf[column] == INVALID_DISTRICT).all():
        raise ValueError(
            f"No district reaches min_size_district ({min_size_district}) in a network of "
            f"{len(nodes_gdf)} nodes: there is no valid district to amend the nodes into"
        )
    for number, links in enumerate(stages):
        last = number == len(stages) - 1
        nodes_gdf = _amend_in_passes(nodes_gdf, links, column, min_size_district, strict=last)
    return nodes_gdf


def _amend_in_passes(
    nodes_gdf: gpd.GeoDataFrame,
    edges_gdf: gpd.GeoDataFrame,
    column: str,
    min_size_district: int,
    *,
    strict: bool,
) -> gpd.GeoDataFrame:
    """Amend invalid nodes along ``edges_gdf``, pass after pass, until none is left.

    A pass that amends nothing raises when ``strict``; otherwise it stops there, leaving the
    remaining nodes invalid.
    """
    nodes_gdf = _check_disconnected_districts(nodes_gdf, edges_gdf, column, min_size_district)
    # Bounded: a run needing more passes than there are nodes is going round in circles, with
    # nodes trading districts pass after pass.
    max_passes = len(nodes_gdf)
    passes = 0
    while INVALID_DISTRICT in nodes_gdf[column].unique():
        passes += 1
        if passes > max_passes:
            raise ValueError(
                f"Amending did not settle within {max_passes} passes; "
                + _describe_invalid_nodes(nodes_gdf, column)
            )
        previous = nodes_gdf[column].to_numpy(copy=True)
        nodes_gdf[column] = _amend_pass(nodes_gdf, edges_gdf, column)
        nodes_gdf = _check_disconnected_districts(nodes_gdf, edges_gdf, column, min_size_district)
        # Compared by value, so a change of dtype alone does not count as progress.
        if np.array_equal(nodes_gdf[column].to_numpy(), previous):
            if not strict:
                break
            raise ValueError(
                "A pass amended no node; " + _describe_invalid_nodes(nodes_gdf, column)
            )
    return nodes_gdf


def _describe_invalid_nodes(nodes_gdf: gpd.GeoDataFrame, column: str) -> str:
    """Name the nodes still without a valid district, the first 20 of them."""
    invalid = nodes_gdf.loc[nodes_gdf[column] == INVALID_DISTRICT, "nodeID"].tolist()
    return f"{len(invalid)} node(s) cannot be amended into a valid district: {invalid[:20]}"


def _require_connected(nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame) -> None:
    """Raise if the network is not a single connected component."""
    graph = nx.Graph()
    graph.add_nodes_from(nodes_gdf["nodeID"])
    graph.add_edges_from(zip(edges_gdf["u"], edges_gdf["v"], strict=True))
    if graph.number_of_nodes() and not nx.is_connected(graph):
        raise ValueError(
            "The network is not connected: remove its islands first "
            "(cityImage's remove_disconnected_islands), as they can never join a valid district"
        )


def _amend_pass(
    nodes_gdf: gpd.GeoDataFrame,
    edges_gdf: gpd.GeoDataFrame,
    column: str,
) -> pd.Series:
    """One pass of amending: every invalid node joins its most plausible neighbouring district.

    The districts are read as they stand at the start of the pass; ``nodes_gdf`` is indexed by
    ``nodeID``.
    """
    amended = nodes_gdf[column].astype(int)
    invalid = nodes_gdf.index[nodes_gdf[column] == INVALID_DISTRICT]
    if invalid.empty:
        return amended
    u, v = edges_gdf["u"].to_numpy(), edges_gdf["v"].to_numpy()
    ends = pd.DataFrame({"node": np.concatenate([u, v]), "other": np.concatenate([v, u])})
    ends = ends[ends["node"].isin(invalid) & (ends["node"] != ends["other"])]
    neighbours = ends.groupby("node", sort=False)["other"].agg(list)
    for node_id in invalid:
        amended[node_id] = _amend_node_membership(
            node_id, neighbours.get(node_id, []), nodes_gdf, column
        )
    return amended


def _amend_node_membership(
    node_id: Any,
    neighbours: list[Any],
    nodes_gdf: gpd.GeoDataFrame,
    column: str,
) -> int:
    """The district an invalid node joins: the one most of its neighbours belong to; of districts
    as many belong to, that of the nearest of those neighbours, then the lowest;
    ``INVALID_DISTRICT`` when no neighbour has a valid one."""
    positions = nodes_gdf.index.get_indexer(pd.unique(np.asarray(neighbours)))
    tmp_nodes = nodes_gdf.iloc[np.sort(positions[positions >= 0])]
    tmp_nodes = tmp_nodes[tmp_nodes[column] != INVALID_DISTRICT]

    if tmp_nodes.empty:
        return INVALID_DISTRICT

    counts = tmp_nodes[column].value_counts()
    tied = counts[counts == counts.max()].index
    if len(tied) == 1:
        return int(tied[0])

    # Of the districts as many neighbours belong to, the nearest neighbour's; at the same
    # distance, the lowest district.
    candidates = tmp_nodes[tmp_nodes[column].isin(tied)]
    distance = candidates.geometry.distance(nodes_gdf.loc[node_id].geometry).to_numpy()
    nearest = candidates[column].to_numpy()[np.isclose(distance, distance.min())]
    return int(nearest.min())


def _check_disconnected_districts(
    nodes_gdf: gpd.GeoDataFrame,
    edges_gdf: gpd.GeoDataFrame,
    column: str,
    min_size: int = 10,
) -> gpd.GeoDataFrame:
    """Mark too-small/disconnected districts as invalid.

    A district of fewer than ``min_size`` nodes is invalid. Otherwise only its largest part
    connected by its own streets (both ends in the district) keeps it; the other nodes are
    invalid. Of two largest parts, the one with the lowest point (smallest x, then y) stays.
    One graph holds the streets inside every district, so its connected components are the
    districts' parts.
    """
    nodes_gdf = nodes_gdf.copy()
    districts = nodes_gdf[column]
    valid = districts.notna() & (districts != INVALID_DISTRICT)

    sizes = districts[valid].value_counts()
    too_small = valid & districts.map(sizes).lt(min_size)
    nodes_gdf.loc[too_small, column] = INVALID_DISTRICT
    valid &= ~too_small

    node_ids = nodes_gdf["nodeID"].to_numpy()
    district_of = pd.Series(districts[valid].to_numpy(), index=node_ids[valid.to_numpy()])
    district_of = district_of[~district_of.index.duplicated()]
    u, v = edges_gdf["u"].to_numpy(), edges_gdf["v"].to_numpy()
    du, dv = district_of.reindex(u).to_numpy(), district_of.reindex(v).to_numpy()
    inside = pd.notna(du) & pd.notna(dv) & (du == dv)

    graph = nx.Graph()
    graph.add_nodes_from(district_of.index)
    graph.add_edges_from(zip(u[inside], v[inside], strict=True))

    # Of a district's largest parts, the one with the lowest point (smallest x, then y) stays,
    # whatever the order of the rows.
    point = {node: (p.x, p.y) for node, p in zip(node_ids, nodes_gdf.geometry, strict=True)}
    best: dict[Any, tuple[int, tuple[int, tuple[float, float]]]] = {}
    component_of: dict[Any, int] = {}
    for number, component in enumerate(nx.connected_components(graph)):
        district = district_of[next(iter(component))]
        for node in component:
            component_of[node] = number
        rank = (-len(component), min(point[node] for node in component))
        if district not in best or rank < best[district][1]:
            best[district] = (number, rank)

    keep = {number for number, _ in best.values()}
    component = pd.Series(node_ids).map(component_of)
    cut_off = valid.to_numpy() & ~component.isin(keep).to_numpy()
    nodes_gdf.loc[cut_off, column] = INVALID_DISTRICT
    return nodes_gdf


def find_gateways(
    nodes_gdf: gpd.GeoDataFrame,
    edges_gdf: gpd.GeoDataFrame,
    column: str,
) -> gpd.GeoDataFrame:
    """Identify nodes lying on a district boundary.

    ``gateway`` is 1 for a node joined by a street to a node of another district (``column``),
    otherwise 0. A missing district counts as a district of its own; the ends of a street that
    are not in ``nodes_gdf`` are ignored.
    """
    nodes_gdf = nodes_gdf.copy()
    district = pd.Series(pd.factorize(nodes_gdf[column])[0], index=nodes_gdf["nodeID"].to_numpy())
    district = district[~district.index.duplicated()]
    u, v = edges_gdf["u"].to_numpy(), edges_gdf["v"].to_numpy()
    ends = pd.DataFrame({"node": np.concatenate([u, v]), "other": np.concatenate([v, u])})
    ends = ends[ends["node"].isin(district.index) & ends["other"].isin(district.index)]
    differ = district.reindex(ends["node"]).to_numpy() != district.reindex(ends["other"]).to_numpy()
    nodes_gdf["gateway"] = nodes_gdf["nodeID"].isin(ends["node"][differ]).astype("int64")
    return nodes_gdf
