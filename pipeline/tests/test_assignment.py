"""Parks, railways and main roads on the streets, checked street by street against plain shapely."""
import sys
from pathlib import Path

import geopandas as gpd
import pytest
import shapely
from shapely.geometry import LineString, MultiLineString, Polygon, box

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cityimage import barriers as sb  # noqa: E402

CRS = "EPSG:3003"


def square(x0, y0, x1, y1):
    return box(x0, y0, x1, y1).exterior


@pytest.fixture
def barriers():
    """Barriers over a grid of streets 100 m apart. Barrier 20 has two rows: one crosses the street
    x = 100, the other only touches it."""
    rows = [
        (10, "water", LineString([(150, -50), (150, 350)])),
        (3, "railway", square(210, 210, 290, 290)),
        (7, "road", LineString([(120, -80), (120, 0)])),
        (20, "road", LineString([(60, 50), (140, 50)])),
        (20, "road", LineString([(100, 80), (60, 80)])),
        (41, "park", square(90, 190, 210, 210)),
        # A park with an enclave, and another park inside it.
        (50, "park", MultiLineString([square(-80, 120, 80, 280), square(-40, 160, 40, 240)])),
        (51, "park", square(-20, 250, 20, 270)),
    ]
    ids, kinds, lines = zip(*rows, strict=True)
    return gpd.GeoDataFrame({"barrierID": ids, "barrier_type": kinds}, geometry=list(lines), crs=CRS)


def streets(*lines):
    return gpd.GeoDataFrame({"edgeID": range(len(lines))}, geometry=[LineString(c) for c in lines], crs=CRS)


@pytest.fixture
def grid():
    steps = range(0, 400, 100)
    return streets(*[[(x, y), (x + 100, y)] for x in steps[:-1] for y in steps],
                   *[[(x, y), (x, y + 100)] for x in steps for y in steps[:-1]])


def parks(*polygons):
    return gpd.GeoDataFrame({"leisure": ["park"] * len(polygons)}, geometry=list(polygons), crs=CRS)


def test_each_large_park_is_a_barrier_of_its_own():
    near = [box(0, 0, 400, 400), box(415, 0, 815, 400)]
    found = sb.park_barriers(parks(*near, box(0, 1000, 100, 1100)))
    assert list(found["barrier_type"]) == ["park", "park"]
    for outline, park in zip(found.geometry, near, strict=True):
        assert Polygon(outline).symmetric_difference(park).area < 1.0


def test_a_wide_hole_is_in_the_outline_and_a_narrow_one_is_closed():
    wide, narrow = square(200, 200, 400, 400), square(50, 50, 60, 550)
    found = sb.park_barriers(parks(Polygon(square(0, 0, 600, 600), [wide, narrow])))
    assert len(found) == 1
    assert found.distance(wide).min() < 0.05
    assert found.distance(narrow).min() > 1
    found["barrierID"] = 0
    inside = streets([(280, 300), (320, 300)], [(100, 100), (150, 100)])
    assert list(sb.along_within_parks(inside, found)["w_parks"]) == [[], [0]]


def test_a_city_without_parks_has_no_park_barrier():
    found = sb.park_barriers(parks())
    assert found.empty and found.crs == CRS and list(found.columns) == ["barrier_type", "geometry"]


def test_a_street_is_in_the_parks_it_enters(barriers):
    edges = streets([(100, 200), (200, 200)],  # inside a park
                    [(-20, 180), (20, 220)],   # in the enclave of another
                    [(0, 130), (0, 200)],      # from that park into its enclave
                    [(-40, 160), (40, 160)],   # along the enclave's edge
                    [(0, 245), (0, 265)])      # into a park within a park
    found = sb.along_within_parks(edges, barriers)["w_parks"]
    assert [sorted(ids) for ids in found] == [[41], [], [50], [], [50, 51]]


@pytest.mark.parametrize("offset", [25, 100])
def test_a_barrier_is_along_the_streets_that_see_it(grid, barriers, offset):
    found = sb.barriers_along(grid, barriers, offset=offset)
    lines = list(grid.geometry)
    some = 0
    for position, line in enumerate(lines):
        met = {i for i, g in zip(barriers.barrierID, barriers.geometry, strict=True) if line.intersects(g)}
        expected = set()
        for i, geometry in zip(barriers.barrierID, barriers.geometry, strict=True):
            sight = shapely.shortest_line(line.interpolate(0.5, normalized=True), geometry)
            near = box(*line.buffer(offset).bounds)
            hidden = any(other.intersects(sight) and box(*other.bounds).intersects(near)
                         for k, other in enumerate(lines) if k != position)
            if i not in met and line.distance(geometry) <= offset and not hidden:
                expected.add(i)
        assert sorted(found.iloc[position]) == sorted(expected)
        some += len(expected)
    assert some


def test_the_order_of_streets_and_barriers_does_not_matter(grid, barriers):
    def answer(edges, layer):
        edges = sb.along_within_parks(edges, layer)
        edges["along"] = sb.barriers_along(edges, layer, offset=100)
        return {i: (sorted(p), sorted(a)) for i, p, a in
                edges[["edgeID", "w_parks", "along"]].itertuples(index=False)}
    assert answer(grid, barriers) == answer(grid.iloc[::-1], barriers.iloc[::-1])


def test_without_barriers_or_streets_the_answer_is_empty(grid, barriers):
    none = barriers.iloc[:0]
    assert all(ids == [] for ids in sb.along_within_parks(grid, none)["w_parks"])
    assert all(ids == [] for ids in sb.barriers_along(grid, none))
    assert sb.barriers_along(grid.iloc[:0], barriers).tolist() == []
