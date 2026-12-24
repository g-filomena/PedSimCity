"""Statistical zones of England and Wales, from the ONS Open Geography service.

Shared by the ONS adapters (``01_census_ons.py``, ``employment_bres.py``). A zone's name is its local
authority's followed by a number (``Liverpool 001A``), so the zones of an authority are found by name.
"""

from __future__ import annotations

import json
import urllib.parse
import urllib.request

import geopandas as gpd
import pandas as pd

import paths

SERVICE = "https://services1.arcgis.com/ESMARspQHYMw9BZ9/arcgis/rest/services/{service}/FeatureServer/{number}/query"
CRS = "EPSG:27700"
PAGE = 500


def add_arguments(parser) -> None:
    """``--city`` and ``--authorities``, the same for every ONS adapter."""
    parser.add_argument("--city", required=True, help="folder and file prefix, e.g. Liverpool")
    parser.add_argument("--authorities", default=None,
                        help="local authorities to take the zones of, separated by commas, named as in "
                             "the zones (e.g. 'Liverpool,St. Helens'); without it, the zones that hold "
                             "a node of the city's network")


def zones(args, layer: str, code: str, name: str) -> gpd.GeoDataFrame:
    """The zones of ``layer`` (``service/number``) the city needs: ``code``, ``name``, ``geometry``."""
    if args.authorities:
        wanted = [authority.strip() for authority in args.authorities.split(",") if authority.strip()]
        like = " OR ".join(f"{name} LIKE '{a.replace(chr(39), chr(39) * 2)} %'" for a in wanted)
        found = _query(layer, code, name, {"where": like})
        found = found[found[name].str.rsplit(" ", n=1).str[0].isin(wanted)]
        missing = set(wanted) - set(found[name].str.rsplit(" ", n=1).str[0])
        if missing:
            raise SystemExit(f"no zones for {', '.join(sorted(missing))}: check the spelling")
    else:
        nodes = gpd.read_file(paths.require_input(args.city, "nodes.gpkg", "the street network"))
        nodes = nodes.to_crs(CRS)
        found = _query(layer, code, name, {
            "where": "1=1", "geometry": ",".join(str(v) for v in nodes.total_bounds),
            "geometryType": "esriGeometryEnvelope", "inSR": "27700",
            "spatialRel": "esriSpatialRelIntersects"})
        found = found.iloc[sorted(set(found.sindex.query(nodes.geometry, predicate="intersects")[1]))]
        if found.empty:
            raise SystemExit(f"no zone of England and Wales holds a node of {args.city}")
    found = found.sort_values(code).reset_index(drop=True)
    found["geometry"] = found.geometry.make_valid()
    if found[code].duplicated().any():
        raise ValueError(f"{layer}: a zone is given twice")
    return found


def _query(layer: str, code: str, name: str, conditions: dict) -> gpd.GeoDataFrame:
    """Every feature that meets ``conditions``, page after page."""
    service, number = layer.rsplit("/", 1)
    pages, offset = [], 0
    while True:
        query = {"outFields": f"{code},{name}", "outSR": "27700", "f": "geojson",
                 "orderByFields": code, "resultOffset": offset, "resultRecordCount": PAGE, **conditions}
        request = urllib.request.Request(SERVICE.format(service=service, number=number),
                                         urllib.parse.urlencode(query).encode())
        with urllib.request.urlopen(request, timeout=300) as response:
            page = json.load(response)
        if "error" in page:
            raise RuntimeError(f"{layer}: {page['error'].get('message')} {page['error'].get('details')}")
        if page["features"]:
            pages.append(gpd.GeoDataFrame.from_features(page["features"], crs=CRS))
        offset += len(page["features"])
        if len(page["features"]) < PAGE:
            break
    if not pages:
        return gpd.GeoDataFrame({code: [], name: []}, geometry=[], crs=CRS)
    return gpd.GeoDataFrame(pd.concat(pages, ignore_index=True), crs=CRS)[[code, name, "geometry"]]
