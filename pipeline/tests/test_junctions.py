"""The nodes of one junction: its centrality, and what is seen from it."""
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd
import pytest
from shapely.geometry import LineString, Point

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import junctions as jn  # noqa: E402

CRS = "EPSG:3003"


@pytest.fixture
def crossroads():
    """Four corners 10 m apart joined by crossings, a street of 100 m leaving from each side."""
    points = {1: (0, 0), 2: (10, 0), 3: (10, 10), 4: (0, 10),
              5: (-100, 0), 6: (110, 0), 7: (110, 10), 8: (-100, 10)}
    links = [(1, 2), (2, 3), (3, 4), (4, 1), (1, 5), (2, 6), (3, 7), (4, 8)]
    nodes = gpd.GeoDataFrame({"nodeID": list(points)}, geometry=[Point(p) for p in points.values()],
                             crs=CRS)
    lines = [LineString([points[u], points[v]]) for u, v in links]
    edges = gpd.GeoDataFrame(
        {"edgeID": range(len(links)), "u": [u for u, _ in links], "v": [v for _, v in links],
         "length": [line.length for line in lines]}, geometry=lines, crs=CRS)
    return nodes, edges


@pytest.fixture
def lines():
    """Building 50 is seen from two corners, building 51 from one, building 52 from a street end."""
    rows = [(1, 50, 400), (3, 50, 500), (2, 51, 300), (6, 52, 350)]
    return gpd.GeoDataFrame(
        [{"nodeID": n, "buildingID": b, "geometry": LineString([(0, 0), (d, 0)])} for n, b, d in rows],
        crs=CRS)


def test_the_corners_are_one_junction(crossroads):
    junction = jn.junctions(*crossroads)
    assert junction.loc[[1, 2, 3, 4]].nunique() == 1
    assert junction.loc[[1, 5, 6]].nunique() == 3


def test_every_corner_has_the_centrality_of_the_junction(crossroads):
    centrality = jn.junction_centrality(*crossroads)
    corners = centrality.loc[[1, 2, 3, 4]]
    assert corners.nunique() == 1
    # The six pairs of the four street ends all go through the junction; no corner has them all.
    assert corners.iloc[0] == 6
    assert (centrality.loc[[5, 6, 7, 8]] == 0).all()


def test_without_a_tolerance_each_node_is_a_junction(crossroads):
    assert jn.junctions(*crossroads, tolerance=0).nunique() == 8


def test_a_building_is_seen_once_from_a_junction(crossroads, lines):
    once = jn.one_line_per_junction(lines, jn.junctions(*crossroads))
    assert sorted(zip(once.nodeID, once.buildingID, strict=True)) == [(2, 51), (3, 50), (6, 52)]


def test_every_corner_sees_what_the_junction_sees(crossroads, lines):
    seen = jn.seen_from_junction(lines, jn.junctions(*crossroads))
    by_node = seen.groupby("nodeID").buildingID.agg(lambda ids: sorted(ids)).to_dict()
    assert by_node == {1: [50, 51], 2: [50, 51], 3: [50, 51], 4: [50, 51], 6: [52]}
    own = pd.Series(seen.geometry.length.to_numpy(), index=[seen.nodeID, seen.buildingID])
    assert own[(1, 50)] == 400 and own[(4, 50)] == 500
    assert set(seen.columns) == set(lines.columns)
