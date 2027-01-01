"""The census adapter of Italy: the shares of the residents have to be numbers in the GeoPackage."""
import importlib.util
import sqlite3
import sys
from pathlib import Path

import geopandas as gpd
import pandas as pd
import pytest
from shapely.geometry import Point

ACTIVITY = Path(__file__).resolve().parents[1] / "activity"
sys.path.insert(0, str(ACTIVITY.parent))

spec = importlib.util.spec_from_file_location("census_istat", ACTIVITY / "01_census_istat.py")
census = importlib.util.module_from_spec(spec)
spec.loader.exec_module(census)


def test_shares_are_written_as_numbers(tmp_path):
    """A zone without adults, as the industrial areas, is enough to turn a column into text."""
    shares = census.share_of_adults(pd.Series([10.0, 0.0, 60.0]), pd.Series([40.0, 0.0, 50.0]))
    assert shares.tolist() == pytest.approx([0.25, 0.0, 1.0])

    layer = tmp_path / "census.gpkg"
    gpd.GeoDataFrame({"retiree_pct": shares}, geometry=[Point(i, 0) for i in range(3)], crs=32632).to_file(layer, layer="census")
    with sqlite3.connect(layer) as db:
        types = {row[1]: row[2] for row in db.execute("PRAGMA table_info(census)")}
    assert types["retiree_pct"] == "REAL"
