"""Rivers as barriers: both banks of a reach as one, and the first street on each side of it."""
import sys
from pathlib import Path

import geopandas as gpd
import pytest
from shapely.geometry import LineString, MultiLineString, box

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cityimage import barriers as sb  # noqa: E402

CRS = "EPSG:3003"


def layer(rows, *columns):
    return gpd.GeoDataFrame([dict(zip(columns, row, strict=True)) for row in rows], crs=CRS)


def streets(**lines):
    rows = [(i, name, LineString(line)) for i, (name, line) in enumerate(lines.items())]
    return layer(rows, "edgeID", "name", "geometry")


def along(edges, barriers, **options):
    found = sb.along_water(edges, barriers, **options)
    return dict(zip(found["name"], found["a_rivers"], strict=True))


@pytest.fixture
def river():
    """Two banks 200 m apart, the axis between them, and a canal along the south bank."""
    barriers = layer(
        [("water", LineString([(0, 0), (1000, 0)])),
         ("water", LineString([(0, 200), (600, 200)])),
         ("water", LineString([(600, 200), (1000, 200)])),
         ("water", LineString([(0, -300), (1000, -300)])),
         ("park", box(0, 600, 100, 700).exterior)],
        "barrier_type", "geometry")
    waterways = layer(
        [("river", LineString([(0, 100), (500, 100)])),
         ("river", LineString([(500, 100), (1000, 100)])),
         ("canal", LineString([(0, -300), (1000, -300)]))],
        "waterway", "geometry")
    return barriers, waterways


def numbered(barriers):
    barriers = barriers.copy()
    barriers["barrierID"] = range(len(barriers))
    return barriers


def test_the_banks_of_a_river_are_one_barrier(river):
    merged = sb.one_barrier_per_reach(*river)
    water = merged[merged["barrier_type"] == "water"].geometry
    assert sorted(water.length.round()) == [1000, 2000]
    assert (merged["barrier_type"] == "park").sum() == 1


def test_a_canal_beside_a_river_does_not_take_its_bank(river):
    barriers, waterways = river
    barriers.loc[3, "geometry"] = LineString([(0, -20), (1000, -20)])
    waterways.loc[2, "geometry"] = LineString([(0, -20), (1000, -20)])
    water = sb.one_barrier_per_reach(barriers, waterways)
    water = water[water["barrier_type"] == "water"].geometry
    assert sorted(water.length.round()) == [1000, 2000]


def test_water_without_an_axis_keeps_its_rows(river):
    merged = sb.one_barrier_per_reach(river[0], river[1].iloc[:0])
    assert (merged["barrier_type"] == "water").sum() == 4


def test_a_river_is_cut_at_a_confluence(river):
    barriers, waterways = river
    waterways.loc[2, "geometry"] = LineString([(500, 100), (500, 900)])
    water = sb.one_barrier_per_reach(barriers.iloc[:3], waterways)
    assert sorted(water.length.round()) == [1000, 1000]


def test_the_first_street_on_each_side(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    po = barriers.loc[barriers.geometry.length.round() == 2000, "barrierID"].item()
    found = along(streets(
        south=[(0, -20), (1000, -20)], south_behind=[(0, -60), (1000, -60)],
        north=[(0, 280), (1000, 280)], north_behind=[(0, 295), (1000, 295)],
    ), barriers)
    assert found == {"south": [po], "south_behind": [], "north": [po], "north_behind": []}


def test_the_street_behind_is_first_where_there_is_none_in_front(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    found = along(streets(
        front=[(0, -20), (500, -20)], behind=[(0, -60), (1000, -60)], far=[(0, 310), (1000, 310)],
    ), barriers)
    assert found["front"] and found["behind"] and not found["far"]
    assert along(streets(far=[(0, 310), (1000, 310)]), barriers, limit=150)["far"]


def test_a_street_ending_on_the_riverside_is_not_along_it(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    found = along(streets(
        west=[(0, -20), (500, -40)], east=[(500, -40), (1000, -20)], side=[(500, -40), (500, -200)],
    ), barriers)
    assert found["west"] and found["east"] and not found["side"]


def test_a_bridge_is_not_along_the_river_it_crosses(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    edges = streets(
        ramp=[(500, -20), (500, 60)], middle=[(500, 60), (500, 140)], landing=[(500, 140), (500, 220)],
        river_road=[(0, -20), (500, -20)])
    found = sb.along_water(edges, barriers, water_surfaces=gpd.GeoSeries([box(0, 0, 1000, 200)], crs=CRS))
    assert found["bridge"].tolist() == [True, True, True, False]
    assert found["a_rivers"].map(len).tolist() == [0, 0, 0, 1]


def test_a_riverside_road_over_a_tributary_is_along_the_river(river):
    barriers, waterways = river
    barriers.loc[3, "geometry"] = LineString([(500, 0), (500, -300)])
    # It ends at the bank: the river is one reach.
    waterways.loc[2, "geometry"] = LineString([(500, 0), (500, -300)])
    barriers = numbered(sb.one_barrier_per_reach(barriers, waterways))
    po = barriers.loc[barriers.geometry.length.round() == 2000, "barrierID"].item()
    assert along(streets(road=[(0, -20), (1000, -20)]), barriers) == {"road": [po]}


def test_a_canal_with_no_banks_has_a_first_street_on_both_sides():
    canal = numbered(layer([("water", LineString([(0, 0), (1000, 0)]))], "barrier_type", "geometry"))
    found = along(streets(near=[(0, -10), (1000, -10)], across=[(0, 30), (1000, 30)]), canal)
    assert found == {"near": [0], "across": [0]}


def test_at_a_bend_the_riverside_is_first_and_not_the_street_leaving_it():
    bank = numbered(layer(
        [("water", LineString([(0, 0), (500, 0), (500, 500)]))], "barrier_type", "geometry"))
    found = along(streets(
        leaving=[(470, 30), (300, 200)], west=[(0, 30), (470, 30)], north=[(470, 30), (470, 500)],
    ), bank)
    assert found == {"leaving": [], "west": [0], "north": [0]}


def test_water_behind_other_water_is_not_along_the_street():
    barriers = numbered(layer(
        [("water", LineString([(0, 0), (1000, 0)])), ("water", LineString([(0, 70), (1000, 70)]))],
        "barrier_type", "geometry"))
    assert along(streets(road=[(0, -20), (1000, -20)]), barriers) == {"road": [0]}


def test_streets_read_from_a_city_layer_are_multi_lines(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    edges = streets(south=[(0, -20), (1000, -20)], south_behind=[(0, -60), (1000, -60)])
    edges["geometry"] = [MultiLineString([line]) for line in edges.geometry]
    assert [len(ids) for ids in along(edges, barriers).values()] == [1, 0]


def test_a_stretch_its_axis_is_not_seen_from_goes_with_the_next_one(river):
    barriers, waterways = river
    # A pier 40 m into the river: its landward face looks away from the axis.
    barriers.loc[0, "geometry"] = LineString(
        [(0, 0), (480, 0), (480, 30), (440, 30), (440, 40), (520, 40), (520, 0), (1000, 0)])
    water = sb.one_barrier_per_reach(barriers, waterways)
    assert (water["barrier_type"] == "water").sum() == 2


def test_the_road_behind_a_riverside_path_is_along_the_river_too(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    edges = streets(path=[(0, -10), (1000, -10)], cycleway=[(0, -15), (1000, -15)],
                    road=[(0, -40), (1000, -40)], road_behind=[(0, -70), (1000, -70)])
    edges["highway"] = ["footway", "cycleway", "tertiary", "primary"]
    assert [len(ids) for ids in along(edges, barriers).values()] == [1, 0, 1, 0]


def test_a_sidewalk_is_its_road_and_not_a_path(river):
    barriers = numbered(sb.one_barrier_per_reach(*river))
    edges = streets(path=[(0, -10), (1000, -10)], sidewalk=[(0, -30), (1000, -30)],
                    other_sidewalk=[(0, -50), (1000, -50)])
    edges["highway"] = "footway"
    edges["streetClass"] = ["footway", "primary", "primary"]
    assert [len(ids) for ids in along(edges, barriers).values()] == [1, 1, 0]
