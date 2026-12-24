"""The census and employment adapters of England and Wales, on made-up tables."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import geopandas as gpd
import pandas as pd
import pytest
from shapely.geometry import Point, box

ACTIVITY = Path(__file__).resolve().parents[1] / "activity"
sys.path.insert(0, str(ACTIVITY.parent))
sys.path.insert(0, str(ACTIVITY))
import ons_zones  # noqa: E402

spec = importlib.util.spec_from_file_location("census_ons", ACTIVITY / "01_census_ons.py")
census = importlib.util.module_from_spec(spec)
spec.loader.exec_module(census)

BANDS = ["Age: Aged 4 years and under", *[f"Age: Aged {a} to {a + 4} years" for a in range(5, 85, 5)],
         "Age: Aged 85 years and over"]


@pytest.fixture
def tables():
    """Two zones: ten people of every band in A, only people of 15-24 and 85+ in B."""
    sex = pd.DataFrame({"Sex: All persons; measures: Value": [180, 40],
                        "Sex: Female; measures: Value": [90, 10]}, index=["A", "B"])
    age = pd.DataFrame(0, index=["A", "B"], columns=["Age: Total", *BANDS])
    age.loc["A", BANDS] = 10
    age.loc["B", ["Age: Aged 15 to 19 years", "Age: Aged 20 to 24 years"]] = 15
    age.loc["B", "Age: Aged 85 years and over"] = 10
    age["Age: Total"] = age[BANDS].sum(axis=1)
    return sex, age


def test_shares_are_over_the_residents_of_15_and_over(tables):
    out = census.population(["B", "A"], *tables)
    assert out.residents.tolist() == [40, 180]
    assert out.residence_pct.tolist() == pytest.approx([40 / 220, 180 / 220])
    assert out.female_pct.tolist() == pytest.approx([0.25, 0.5])
    assert out.student_pct.tolist() == pytest.approx([30 / 40, 20 / 150])
    assert out.retiree_pct.tolist() == pytest.approx([10 / 40, 50 / 150])


def test_a_zone_without_data_stops_the_adapter(tables):
    with pytest.raises(ValueError, match="1 zones are not in the census tables"):
        census.population(["A", "C"], *tables)
    sex, age = tables
    with pytest.raises(ValueError, match="age bands"):
        census.population(["A"], sex, age.drop(columns="Age: Aged 30 to 34 years"))


@pytest.fixture
def city(monkeypatch, tmp_path):
    """Four zones in a row, a network whose nodes are in the second and the third."""
    names = ["Upton 001A", "Upton 002A", "Upton Magna 001A", "St. Helens 001A"]
    layer = gpd.GeoDataFrame({"code": ["Z1", "Z2", "Z3", "Z4"], "name": names},
                             geometry=[box(i, 0, i + 1, 1) for i in range(4)], crs=ons_zones.CRS)
    asked = []

    def query(_layer, _code, _name, conditions):
        asked.append(conditions)
        starts = [c.split("'")[1].rstrip("%") for c in conditions["where"].split(" OR ") if "'" in c]
        return layer[[not starts or n.startswith(tuple(starts)) for n in layer.name]].copy()

    nodes = tmp_path / "nodes.gpkg"
    gpd.GeoDataFrame({"nodeID": [0, 1, 2]}, geometry=[Point(1.5, 0.5), Point(1.6, 0.5), Point(2.5, 0.5)],
                     crs=ons_zones.CRS).to_file(nodes, driver="GPKG")
    monkeypatch.setattr(ons_zones, "_query", query)
    monkeypatch.setattr(ons_zones.paths, "require_input", lambda *_: nodes)
    return lambda authorities: ons_zones.zones(
        SimpleNamespace(city="Upton", authorities=authorities), "layer/0", "code", "name").code.tolist()


def test_the_zones_of_the_authorities_named_and_of_no_other(city):
    assert city("Upton") == ["Z1", "Z2"]
    assert city("Upton, St. Helens") == ["Z1", "Z2", "Z4"]
    with pytest.raises(SystemExit, match="St Helens"):
        city("Upton,St Helens")


def test_without_authorities_the_zones_that_hold_a_node(city):
    assert city(None) == ["Z2", "Z3"]
