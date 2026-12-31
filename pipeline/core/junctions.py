"""Functions to identify the junctions of a network that includes the sidewalks.

When the sidewalks are mapped on both sides of the road, a single junction is represented by several
nodes (the corners and the ends of the crossings), a few metres apart. Measures computed by node would
then consider the same junction more than once. The functions assign each node to a junction, without
modifying the network, and compute by junction the betweenness centrality and the visible buildings.
"""

from __future__ import annotations

import cityImage as ci
import geopandas as gpd
import pandas as pd

# maximum distance between two nodes of the same junction (m)
JUNCTION_M = 15.0


def junctions(
    nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame, tolerance: float = JUNCTION_M
) -> pd.Series:
    """The function assigns each node to a junction. Nodes belong to the same junction when they are
    connected by street segments and lie within the tolerance from each other.

    Parameters
    ----------
    nodes_gdf: Point GeoDataFrame
        The nodes (junctions) GeoDataFrame.
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    tolerance: float
        Maximum distance, in metres, between two nodes of the same junction. When 0, each node is
        considered a junction.

    Returns
    -------
    junction: Series
        The junction ID (integer) of each node, indexed by nodeID.
    """
    if tolerance <= 0 or nodes_gdf.empty:
        ids = nodes_gdf["nodeID"].to_numpy()
        return pd.Series(range(len(ids)), index=ids, name="junctionID", dtype="int64")
    return _membership(ci.consolidate_nodes(nodes_gdf, edges_gdf, tolerance=tolerance))


def junction_centrality(
    nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame, tolerance: float = JUNCTION_M
) -> pd.Series:
    """The function computes the betweenness centrality of each junction, on the network obtained by
    merging the nodes of each junction into one. The nodes of a junction are assigned the same value.

    Parameters
    ----------
    nodes_gdf: Point GeoDataFrame
        The nodes (junctions) GeoDataFrame.
    edges_gdf: LineString GeoDataFrame
        The street segments GeoDataFrame.
    tolerance: float
        Maximum distance, in metres, between two nodes of the same junction.

    Returns
    -------
    centrality: Series
        The betweenness centrality, weighted by length, indexed by nodeID.
    """
    if tolerance <= 0:
        graph = ci.graph_from_gdf(nodes_gdf, edges_gdf)
        centrality = ci.calculate_centrality(graph, measure="betweenness", weight="length")
        return pd.Series(centrality).reindex(nodes_gdf["nodeID"].to_numpy())
    merged = ci.consolidate_nodes(nodes_gdf, edges_gdf, tolerance=tolerance)
    graph = ci.graph_from_gdf(merged, ci.consolidate_edges(edges_gdf, merged))
    centrality = ci.calculate_centrality(graph, measure="betweenness", weight="length")
    return _membership(merged).map(centrality)


def one_line_per_junction(
    sight_lines_gdf: gpd.GeoDataFrame, junction: pd.Series
) -> gpd.GeoDataFrame:
    """The function keeps one sight line per junction and building, the longest, so that a building visible
    from a junction is counted once, regardless of the number of nodes of the junction.

    Parameters
    ----------
    sight_lines_gdf: LineString GeoDataFrame
        The Sight Lines GeoDataFrame.
    junction: Series
        The junction ID of each node, indexed by nodeID.

    Returns
    -------
    sight_lines_gdf: LineString GeoDataFrame
        The selected sight lines.
    """
    if sight_lines_gdf.empty:
        return sight_lines_gdf
    keys = pd.DataFrame({
        "building": sight_lines_gdf["buildingID"].astype(int).to_numpy(),
        "junction": sight_lines_gdf["nodeID"].astype(int).map(junction).to_numpy(),
        "node": sight_lines_gdf["nodeID"].astype(int).to_numpy(),
        "length": sight_lines_gdf.geometry.length.to_numpy(),
    })
    longest = keys.sort_values(["length", "node"], ascending=[False, True], kind="stable") \
        .drop_duplicates(["building", "junction"]).index.sort_values()
    return sight_lines_gdf.iloc[longest]


def seen_from_junction(
    sight_lines_gdf: gpd.GeoDataFrame, junction: pd.Series
) -> gpd.GeoDataFrame:
    """The function extends the sight lines of each node to the buildings visible from the other nodes of
    its junction. A node keeps its own sight lines; for the buildings visible only from another node of
    the junction, it is assigned the longest sight line of that node. The geometry of the sight line is
    not modified, therefore it starts from the original node.

    Parameters
    ----------
    sight_lines_gdf: LineString GeoDataFrame
        The Sight Lines GeoDataFrame.
    junction: Series
        The junction ID of each node, indexed by nodeID.

    Returns
    -------
    sight_lines_gdf: LineString GeoDataFrame
        The updated Sight Lines GeoDataFrame.
    """
    if sight_lines_gdf.empty:
        return sight_lines_gdf
    sight_lines_gdf = sight_lines_gdf.reset_index(drop=True)
    node = sight_lines_gdf["nodeID"].astype(int)
    lines = sight_lines_gdf.assign(nodeID=node, junctionID=node.map(junction))
    members = junction.rename("member").rename_axis("node").reset_index()
    shared = one_line_per_junction(sight_lines_gdf, junction).index
    shared = lines.loc[shared].merge(members, left_on="junctionID", right_on="member")
    shared["nodeID"] = shared["node"].astype(int)
    seen = pd.concat([lines, shared.drop(columns=["node", "member"])], ignore_index=True)
    seen = seen.drop_duplicates(["nodeID", "buildingID"]).drop(columns="junctionID")
    return gpd.GeoDataFrame(seen, geometry="geometry", crs=sight_lines_gdf.crs) \
        .reset_index(drop=True)


def _membership(merged_nodes: gpd.GeoDataFrame) -> pd.Series:
    """The function returns the merged node of each original node, indexed by the original nodeID."""
    pairs = merged_nodes[["old_nodeID", "nodeID"]].explode("old_nodeID")
    return pd.Series(pairs["nodeID"].astype("int64").to_numpy(),
                     index=pairs["old_nodeID"].astype("int64").to_numpy(), name="junctionID")
