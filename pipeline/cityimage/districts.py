"""Functions to assign the pedestrian nodes to districts and to identify the gateways.

The districts are identified with cityImage on the dual graph of the drive network, and converted into
polygons. Here, the nodes of the pedestrian network are assigned to such polygons.
"""

from __future__ import annotations

from typing import Any

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd

INVALID_DISTRICT = 999999


def _nearest_district(points: gpd.GeoSeries, gdf: gpd.GeoDataFrame, column: str) -> np.ndarray:
    """The function returns, for each point, the district of the closest row. When several rows are equally
    close, the most frequent district amongst them is chosen, then the one with the lowest ID.
    """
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
    """The function assigns each node to the district polygon where it lies or, otherwise, to the closest one.
    When several polygons are equally close, the node is assigned to the most frequent district amongst
    them, then to the one with the lowest ID.

    Parameters
    ----------
    nodes_gdf: Point GeoDataFrame
        The nodes (junctions) GeoDataFrame.
    partitions_gdf: Polygon GeoDataFrame
        The districts GeoDataFrame.
    column: str
        The name of the column containing the district IDs.

    Returns
    -------
    nodes_gdf: Point GeoDataFrame
        The updated nodes GeoDataFrame.
    """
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
) -> gpd.GeoDataFrame:
    """The function amends the district of the nodes that belong to a district smaller than
    min_size_district, or that are disconnected from the rest of their district. These nodes are
    iteratively assigned to a neighbouring district, until each node belongs to a valid one.

    Parameters
    ----------
    nodes_gdf: Point GeoDataFrame
        The nodes (junctions) GeoDataFrame.
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame. The network must be connected.
    column: str
        The name of the column containing the district IDs.
    min_size_district: int
        Minimum number of nodes of a district.

    Returns
    -------
    nodes_gdf: Point GeoDataFrame
        The updated nodes GeoDataFrame, indexed by nodeID.

    Raises
    ------
    ValueError
        If the network is not connected, if no district reaches min_size_district, or if some of the
        nodes cannot be assigned to a valid district.
    """
    nodes_gdf = nodes_gdf.copy()
    nodes_gdf = nodes_gdf.set_index("nodeID", drop=False)
    nodes_gdf.index.name = None

    _require_connected(nodes_gdf, edges_gdf)
    nodes_gdf = _check_disconnected_districts(nodes_gdf, edges_gdf, column, min_size_district)
    if (nodes_gdf[column] == INVALID_DISTRICT).all():
        raise ValueError(
            f"No district reaches min_size_district ({min_size_district}) in a network of "
            f"{len(nodes_gdf)} nodes: there is no valid district to amend the nodes into"
        )
    # more iterations than nodes means that the nodes keep exchanging districts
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
        if np.array_equal(nodes_gdf[column].to_numpy(), previous):
            raise ValueError(
                "A pass amended no node; " + _describe_invalid_nodes(nodes_gdf, column)
            )
    return nodes_gdf


def _describe_invalid_nodes(nodes_gdf: gpd.GeoDataFrame, column: str) -> str:
    """The function lists the nodes without a valid district (the first 20), for the error messages."""
    invalid = nodes_gdf.loc[nodes_gdf[column] == INVALID_DISTRICT, "nodeID"].tolist()
    return f"{len(invalid)} node(s) cannot be amended into a valid district: {invalid[:20]}"


def _require_connected(nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame) -> None:
    """The function raises an error when the network is not connected."""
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
    """The function executes one iteration of the amendment: each invalid node is assigned to one of the
    neighbouring districts, as defined at the beginning of the iteration.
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
    """The function returns the district to which most of the neighbours of a node belong. In case of a tie,
    the district of the closest neighbour is chosen, then the one with the lowest ID. It returns
    INVALID_DISTRICT when none of the neighbours has a valid district.
    """
    positions = nodes_gdf.index.get_indexer(pd.unique(np.asarray(neighbours)))
    tmp_nodes = nodes_gdf.iloc[np.sort(positions[positions >= 0])]
    tmp_nodes = tmp_nodes[tmp_nodes[column] != INVALID_DISTRICT]

    if tmp_nodes.empty:
        return INVALID_DISTRICT

    counts = tmp_nodes[column].value_counts()
    tied = counts[counts == counts.max()].index
    if len(tied) == 1:
        return int(tied[0])

    # tie: closest neighbour, then lowest ID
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
    """The function marks as invalid the nodes of the districts with fewer than min_size nodes, and the nodes
    disconnected from the largest component of their district. When two components have the same size, the
    one that includes the node with the lowest x (then y) coordinate is kept.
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

    # largest component per district; tie: lowest x, then y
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
    """The function identifies the gateways, namely the nodes connected to at least one node that belongs to a
    different district.

    Parameters
    ----------
    nodes_gdf: Point GeoDataFrame
        The nodes (junctions) GeoDataFrame.
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    column: str
        The name of the column containing the district IDs.

    Returns
    -------
    nodes_gdf: Point GeoDataFrame
        The updated nodes GeoDataFrame, with the column "gateway" (1 or 0).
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
