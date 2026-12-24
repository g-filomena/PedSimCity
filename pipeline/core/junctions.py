"""The junctions of a network that draws the sidewalks, where one junction is several nodes.

With a sidewalk on each side of the road, the corners of a junction and the ends of its crossings are
nodes of their own, a few metres apart. What is counted by junction would count such a junction once
per node: the buildings seen from it, the shortest paths through it. The network itself is left as it
is; the nodes only learn which junction they belong to.

- ``junctions``: the junction of every node.
- ``junction_centrality``: the betweenness of the junctions, on every node.
- ``one_line_per_junction``: one sight line per junction and building, for the visibility scores.
- ``seen_from_junction``: the buildings seen from a junction, on every node of it.

On a network with one line per street almost every junction is one node, and nothing changes.
"""

from __future__ import annotations

import cityImage as ci
import geopandas as gpd
import pandas as pd

# Metres: the largest distance between two nodes of one junction.
JUNCTION_M = 15.0


def junctions(
    nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame, tolerance: float = JUNCTION_M
) -> pd.Series:
    """The junction of each node, as integers indexed by ``nodeID``: nodes joined by streets and all
    within ``tolerance`` of each other. With a ``tolerance`` of 0 each node is its own junction."""
    if tolerance <= 0 or nodes_gdf.empty:
        ids = nodes_gdf["nodeID"].to_numpy()
        return pd.Series(range(len(ids)), index=ids, name="junctionID", dtype="int64")
    return _membership(ci.consolidate_nodes(nodes_gdf, edges_gdf, tolerance=tolerance))


def junction_centrality(
    nodes_gdf: gpd.GeoDataFrame, edges_gdf: gpd.GeoDataFrame, tolerance: float = JUNCTION_M
) -> pd.Series:
    """The betweenness of each node's junction, indexed by ``nodeID``: computed, by length, on the
    network with one node per junction, so that the paths through a junction are not shared out among
    its corners. The nodes of a junction have the same value."""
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
    """``sight_lines_gdf`` with one line per junction and building, the longest: a building is seen
    from a junction once, however many nodes the junction has."""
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
    """The sight lines with every node seeing what any node of its junction sees: who stands at a
    junction crosses it, and does not lose a landmark to the corner they stand on.

    A node keeps its own lines; for a building only another corner sees, it gets that corner's
    longest line, with its own ``nodeID`` (the geometry starts at the corner).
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
    """The merged node of each original one, from cityImage's lists of merged nodes."""
    pairs = merged_nodes[["old_nodeID", "nodeID"]].explode("old_nodeID")
    return pd.Series(pairs["nodeID"].astype("int64").to_numpy(),
                     index=pairs["old_nodeID"].astype("int64").to_numpy(), name="junctionID")
