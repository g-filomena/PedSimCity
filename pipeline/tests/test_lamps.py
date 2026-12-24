"""The generic lamp adapter: what an inventory gives lamp by lamp, and what is assumed."""
import importlib.util
import sys
from pathlib import Path

import geopandas as gpd
import pytest
from shapely.geometry import LineString, Point

NIGHT = Path(__file__).resolve().parents[1] / "night"
sys.path.insert(0, str(NIGHT))
spec = importlib.util.spec_from_file_location("lamps_generic", NIGHT / "02_street_lights_generic.py")
generic = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generic)

CRS = "EPSG:3003"


@pytest.fixture
def run(monkeypatch, tmp_path):
    """The adapter on a street of 100 m and the lamps given, returning what it writes."""
    gpd.GeoDataFrame({"edgeID": [0]}, geometry=[LineString([(0, 0), (100, 0)])], crs=CRS).to_file(
        tmp_path / "edges.gpkg", driver="GPKG")

    def adapter(points, **columns):
        gpd.GeoDataFrame(columns, geometry=[Point(p) for p in points], crs=CRS).to_file(
            tmp_path / "streetlights.gpkg", driver="GPKG")
        monkeypatch.setattr(generic.paths, "require_input", lambda _city, suffix, _label: tmp_path / suffix)
        monkeypatch.setattr(generic.paths, "raw_dir", lambda _city: tmp_path)
        monkeypatch.setattr(sys, "argv", ["x", "--city", "Prova"])
        generic.main()
        return gpd.read_file(tmp_path / "Prova_streetlights_with_radius.gpkg")

    return adapter


def test_bare_points_take_the_assumed_physics(run):
    lamps = run([(0, 5), (50, 5)])
    assert set(lamps.potenza_w_max) == {generic.ASSUMED_POWER_W}
    assert set(lamps.altezza_palo_m) == {generic.ASSUMED_HEIGHT_M}
    assert set(lamps.altezza_source) == {"assumed"}


def test_a_lamp_keeps_its_own_values_and_says_which_are_measured(run):
    lamps = run([(0, 5), (50, 5), (90, 5)], power_w_assumed=[30.0, 30.0, None],
                height_m=[7.0, None, 0.0], height_m_assumed=[5.0, 5.0, None])
    assert lamps.potenza_w_max.tolist() == [30.0, 30.0, generic.ASSUMED_POWER_W]
    assert lamps.altezza_palo_m.tolist() == [7.0, 5.0, generic.ASSUMED_HEIGHT_M]
    assert lamps.altezza_source.tolist() == ["measured", "assumed", "assumed"]
    assert lamps.downward_intensity_cd.iloc[2] == pytest.approx(
        lamps.downward_intensity_cd.iloc[0] * generic.ASSUMED_POWER_W / 30.0)


def test_lamps_far_from_the_network_are_left_out(run):
    assert len(run([(50, 5), (50, 400), (50, 9000)])) == 2
    with pytest.raises(ValueError, match="near the network"):
        run([(50, 9000)])
