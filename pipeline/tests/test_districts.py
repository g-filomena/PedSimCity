"""The district of each pedestrian node, and the nodes between two districts."""
import sys
from pathlib import Path

import geopandas as gpd
import networkx as nx
import pytest
from shapely.geometry import LineString, Point, box

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cityimage import districts  # noqa: E402

CRS = "EPSG:3003"
COLUMNS, ROWS = 10, 4


@pytest.fixture
def grid():
    """A grid of 40 nodes: district 1 on the left, 2 on the right, a node of 1 lost in 2 and a
    district 3 of three nodes."""
    at = {x + COLUMNS * y: (x, y) for y in range(ROWS) for x in range(COLUMNS)}
    district = {n: 1 if x < 5 else 2 for n, (x, _) in at.items()}
    district.update({8: 1, 30: 3, 31: 3, 20: 3})
    pairs = [(n, n + 1) for n, (x, _) in at.items() if x < COLUMNS - 1]
    pairs += [(n, n + COLUMNS) for n, (_, y) in at.items() if y < ROWS - 1]
    nodes = gpd.GeoDataFrame({"nodeID": list(at), "district": [district[n] for n in at]},
                             geometry=[Point(100 * x, 100 * y) for x, y in at.values()], crs=CRS)
    point = dict(zip(nodes.nodeID, nodes.geometry, strict=True))
    edges = gpd.GeoDataFrame(pairs, columns=["u", "v"],
                             geometry=[LineString([point[u], point[v]]) for u, v in pairs], crs=CRS)
    return nodes, edges


def test_a_node_has_the_district_it_lies_in_or_the_nearest():
    nodes = gpd.GeoDataFrame({"nodeID": [5, 6, 7]}, geometry=[Point(1, 1), Point(15, 1), Point(24, 1)], crs=CRS)
    areas = gpd.GeoDataFrame({"district": [4, 9]}, geometry=[box(0, 0, 20, 9), box(26, 0, 40, 9)], crs=CRS)
    found = districts.districts_to_nodes_from_polygons(nodes, areas, "district")
    assert list(found["district"]) == [4, 4, 9]
    assert "district" not in nodes


def test_the_gateways_are_the_nodes_joined_to_another_district(grid):
    nodes, edges = grid
    district = dict(zip(nodes.nodeID, nodes.district, strict=True))
    expected = {n for u, v in zip(edges.u, edges.v, strict=True) if district[u] != district[v] for n in (u, v)}
    found = districts.find_gateways(nodes, edges, "district")
    assert set(found.loc[found["gateway"] == 1, "nodeID"]) == expected
    assert set(found["gateway"]) == {0, 1}


def test_small_and_scattered_districts_join_a_neighbour(grid):
    nodes, edges = grid
    found = districts.amend_nodes_membership(nodes, edges, "district", 5)
    graph = nx.from_pandas_edgelist(edges, "u", "v")
    after = found.groupby("district")["nodeID"].apply(list)
    assert set(after.index) == {1, 2}
    assert all(nx.is_connected(graph.subgraph(group)) for group in after)
    # Only the lost node and the small district move.
    before = nodes.set_index("nodeID")["district"]
    moved = found.set_index("nodeID")["district"] != before
    assert set(moved[moved].index) == {8, 20, 30, 31}


def test_an_island_can_join_no_district(grid):
    nodes, edges = grid
    alone = edges[(edges.u != 0) & (edges.v != 0)]
    with pytest.raises(ValueError, match="not connected"):
        districts.amend_nodes_membership(nodes, alone, "district", 5)
