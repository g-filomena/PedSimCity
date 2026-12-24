#!/usr/bin/env python
"""PedSimCity city preparation: build the base simulation layers for a city from OSM.

One parameterised, resumable pipeline built on the cityImage API (>= 3.3), with
the pedestrian network from walkscape (see pipeline/dependencies.py).

Folders (see pipeline/paths.py): raw inputs are read from ``inputData/<City>/``, the
final layers the Java simulation loads are written to ``src/main/resources/<City>/``,
and intermediates (``prep_staging/`` checkpoints, ``prep_config.json``) stay in
``inputData/<City>/`` so the resources folder holds nothing but simulation inputs.

Stages (each checkpointed under ``inputData/<City>/prep_staging/``; re-runs skip
completed stages unless ``--force``):

  buildings   built first (needs no network): two layers. 'obstructions' = the full context set
              (official <City>_officialBuildings.gpkg when supplied, otherwise OSM footprints);
              'buildings' = the analysed subset (see 'studyArea' / --analysis-radius below).
              Heights/base cascade (OSM height tags are NOT used): official layer's own
              height/base -> <City>_buildingHeights.gpkg (overlap join) -> DEM/DSM + DTM rasters,
              with terrain 'base' from the DTM. Land use / DMA always derive from OSM (raw -> OSM
              groups -> DMA) on the whole obstructions set; official footprints borrow them from
              OSM by largest overlap. The obstructions extent drives the network clip below.
  network     pedestrian network from OSM, clipped to the study area (or the obstructions' convex
              hull) + a fixed margin (--network-clip-buffer, default 300 m) -> clean (dead ends are
              kept, nodes are not merged) -> the junction of each node (junctionID,
              core/junctions.py) and its betweenness centrality (Bc_Rd) -> the class of the
              street each edge belongs to (streetClass) -> dual graph
  districts   drive network -> dual graph -> Louvain regions (angular) -> district
              polygons -> district + gateway per pedestrian node (pipeline/cityimage/districts.py)
  elevation   node z from an optional <City>_DTM raster (skipped when absent; z stays 0)
  barriers    road/water/railway/park barriers from OSM, both banks of a river's reach being one ->
              integration into edges (a_rivers, w_parks, p_barr, n_barr; cityimage/barriers.py)
  pois        activity POIs from OSM (amenity/shop/leisure/tourism/sport/office tags,
              the vocabulary pedsim.activity.agents.ActivityPurpose classifies)
  sightlines  3D sight lines nodes -> analysed buildings, occluded by the obstructions
              (requires building heights; skipped when unavailable). Capped at
              --max-sightline-distance metres; occlusion is computed analytically. In the output
              every node sees what any node of its junction sees
  landmarks   structural (against the full obstructions) + visibility + cultural (historic OSM
              elements) + pragmatic components -> global & local landmarkness scores

Optional raw inputs in inputData/<City>/ (also found in the resources folder),
projected in the city CRS: <City>_extent.gpkg (a polygon; when present every OSM download
is confined to it instead of the named place), <City>_officialBuildings.gpkg (official footprints, legacy
name <City>_detailedBuildings.gpkg; its own height/base are used, but when the layer
carries absolute volume elevations Z_MAX_VOL/Z_MIN_VOL the above-ground height is derived
as Z_MAX_VOL - Z_MIN_VOL and base = Z_MIN_VOL, so height means height above ground),
<City>_studyArea.gpkg (polygon delimiting the analysed buildings; without it, use
--analysis-radius or analyse the whole place), <City>_buildingHeights.gpkg (height
polygons joined to footprints by overlap; needs a 'height' field, 'base' optional),
<City>_DTM.tif (terrain) and <City>_DEM.tif / <City>_DSM.tif (surface). DTM alone
gives node z and building base; surface + terrain additionally give building heights
(top - ground). OSM height/building:levels tags are never used for heights.

Final outputs, written to ``src/main/resources/<City>/`` with the names the Java
simulation reads (see ``pedsim.core.engine.Import`` / ``Environment``):

  <City>_nodes.gpkg           nodeID, junctionID, Bc_Rd, district, gateway, z
  <City>_edges.gpkg           edgeID, u, v, highway, streetClass, lit, a_rivers, w_parks, p_barr,
                              n_barr
  <City>_nodesDual.gpkg       edgeID (dual centroids)
  <City>_edgesDual.gpkg       u, v, deg (deflection angle)
  <City>_barriers.gpkg        barrierID, type (road|secondary_road|railway|water|park)
  <City>_buildings.gpkg       buildingID, height, base, land_use, DMA, gScore_sc, lScore_sc
                              (the analysed buildings; landmarks are the runtime subset whose
                              scores pass the thresholds)
  <City>_obstructions.gpkg    buildingID, height, base, land_use, DMA (the full context set
                              used as occluders / neighbours for the scores)
  <City>_POIs.gpkg            poiID + OSM use tags (amenity, shop, leisure, tourism, sport,
                              office) as point features for the activity module
  <City>_sight_lines2D.gpkg   buildingID, nodeID (2D geometry)

Example:
  python pipeline/00_city_preparation.py --city Torino --place "Torino, Italy" --epsg 3003
"""

from __future__ import annotations

import argparse
import ast
import json
import logging
import sys
import time
from datetime import datetime
from pathlib import Path

import geopandas as gpd
import numpy as np
import pandas as pd
import requests

import dependencies

dependencies.require()

import cityImage as ci  # noqa: E402
from walkscape.from_osm import highways_from_osm, pedestrian_network_from_osm  # noqa: E402
from walkscape.from_osm.sidewalks import SIDEWALK_POLICIES  # noqa: E402
from walkscape.streets import street_corridors  # noqa: E402

from cityimage import barriers as street_barriers  # noqa: E402
from cityimage import districts as pedestrian_districts  # noqa: E402
from core import junctions  # noqa: E402
import paths  # noqa: E402
import provenance  # noqa: E402

logging.basicConfig(level=logging.INFO, format="%(asctime)s  %(levelname)s  %(message)s")
log = logging.getLogger("city_preparation")

# Silence the per-file "Created N records" / driver chatter from the GIS I/O stack so the
# pipeline's own progress stays readable.
for _noisy in ("fiona", "fiona.ogrext", "fiona._env", "pyogrio", "pyogrio._io", "rasterio"):
    logging.getLogger(_noisy).setLevel(logging.WARNING)

STAGES = (
    "buildings", "network", "districts", "elevation", "barriers", "pois",
    "sightlines", "landmarks",
)

# The checkpoints each stage writes, and the stages that read them. When a stage is recomputed,
# every checkpoint downstream of it is from the previous run: finalize would otherwise ship, say,
# the new network's edges with the old network's nodes (nodes_districts) or sight lines
# referencing nodeIDs that no longer exist.
STAGE_CHECKPOINTS = {
    "buildings": ("obstructions", "buildings_analysed"),
    "network": ("nodes_network", "edges_network", "nodesDual", "edgesDual"),
    "districts": ("nodes_districts",),
    "elevation": ("nodes_z",),
    "barriers": ("barriers", "edges_barriers"),
    "pois": ("pois",),
    "sightlines": ("sight_lines",),
    "landmarks": ("landmarks",),
}
STAGE_DOWNSTREAM = {
    "buildings": ("sightlines", "landmarks"),
    "network": ("districts", "elevation", "barriers", "sightlines", "landmarks"),
    "districts": (),
    "elevation": ("sightlines",),
    "barriers": (),
    "pois": (),
    "sightlines": ("landmarks",),
    "landmarks": (),
}
# Shipped files written only from a stage's checkpoint, so an invalidated stage would leave them
# behind from the previous run.
STAGE_RESOURCES = {"sightlines": ("_sight_lines2D.gpkg",)}

RASTER_SUFFIXES = (".tif", ".tiff", ".asc", ".vrt")

# OSM downloads go through Overpass, which drops connections intermittently. A failed connection
# is retried after OSM_RETRY_WAIT_S, doubling each time; an empty answer is not a failure.
OSM_ATTEMPTS = 4
OSM_RETRY_WAIT_S = 60


def _from_osm(stage: str, download, *args, **kwargs):
    """Call an OSM download, retrying when the connection to Overpass fails."""
    for attempt in range(1, OSM_ATTEMPTS + 1):
        try:
            return download(*args, **kwargs)
        except requests.exceptions.RequestException as e:
            if attempt == OSM_ATTEMPTS:
                raise
            wait = OSM_RETRY_WAIT_S * 2 ** (attempt - 1)
            log.warning("%s: OSM download failed (%s); retry %d of %d in %d s",
                        stage, type(e).__name__, attempt, OSM_ATTEMPTS - 1, wait)
            time.sleep(wait)


# Columns that hold Python lists in memory and strings on disk.
LIST_COLUMNS = (
    "a_rivers", "w_parks", "p_barr", "n_barr",
    "land_uses", "land_uses_overlap", "intersecting",
)


# ----------------------------------------------------------------------------
# Checkpoint helpers
# ----------------------------------------------------------------------------

def _stringify_list_columns(gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    out = gdf.copy()
    for column in out.columns:
        if column == out.geometry.name:
            continue
        if out[column].apply(lambda v: isinstance(v, (list, tuple, set))).any():
            out[column] = out[column].apply(
                lambda v: str(list(v)) if isinstance(v, (list, tuple, set)) else v
            )
    return out


def _parse_list_columns(gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    def _maybe_parse(value):
        if isinstance(value, str) and value.startswith("[") and value.endswith("]"):
            try:
                return ast.literal_eval(value)
            except (ValueError, SyntaxError):
                return value
        return value

    out = gdf.copy()
    for column in LIST_COLUMNS:
        if column in out.columns:
            out[column] = out[column].apply(_maybe_parse)
    return out


class Stager:
    """Saves/loads per-stage GeoPackage checkpoints under prep_staging/."""

    def __init__(self, staging_dir: Path, force: bool):
        self.dir = staging_dir
        self.force = force
        self.dir.mkdir(parents=True, exist_ok=True)

    def path(self, name: str) -> Path:
        return self.dir / f"{name}.gpkg"

    def done(self, *names: str) -> bool:
        return not self.force and all(self.path(n).exists() for n in names)

    def save(self, name: str, gdf: gpd.GeoDataFrame) -> None:
        _stringify_list_columns(gdf).to_file(self.path(name), driver="GPKG")
        log.info("checkpoint saved: %s (%d features)", self.path(name).name, len(gdf))

    def load(self, name: str) -> gpd.GeoDataFrame:
        return _parse_list_columns(gpd.read_file(self.path(name)))


# ----------------------------------------------------------------------------
# Raw-input helpers
# ----------------------------------------------------------------------------

def _find_raw(args, filename_suffix: str) -> Path | None:
    """First existing ``<City>_<filename_suffix>`` (inputData/ first, then resources)."""
    return paths.find_input(args.city_name, filename_suffix)


def _find_raster(args, kind: str) -> Path | None:
    """Locate an optional <City>_<kind> raster (e.g. Torino_DTM.tif)."""
    for suffix in RASTER_SUFFIXES:
        candidate = _find_raw(args, f"{kind}{suffix}")
        if candidate is not None:
            return candidate
    return None


def _column_unset(gdf: gpd.GeoDataFrame, column: str) -> bool:
    """True when the column is absent or entirely missing/NaN."""
    return column not in gdf.columns or pd.to_numeric(gdf[column], errors="coerce").isna().all()


def _assign_by_largest_overlap(target, source, columns, crs):
    """Copy ``columns`` onto each target polygon from the source polygon it overlaps
    most (by intersection area).

    Used to carry OSM-derived land use / DMA onto official footprints. Target polygons
    with no overlapping source get NaN in ``columns``.
    """
    if (target.crs != crs) or (source.crs != crs):
        raise ValueError(
            f"CRS mismatch in overlap transfer: target {target.crs}, source {source.crs}"
        )
    tgt = target.copy()
    tgt["_tix"] = np.arange(len(tgt))
    src = source[["geometry", *columns]].copy()
    src["_geo_src"] = src.geometry

    joined = gpd.sjoin(tgt[["_tix", "geometry"]], src, predicate="intersects", how="left")
    joined = joined[joined["_geo_src"].notna()]
    if joined.empty:
        for col in columns:
            tgt[col] = np.nan
    else:
        joined["_ov"] = joined.apply(
            lambda r: r["geometry"].intersection(r["_geo_src"]).area, axis=1
        )
        # Keep, per target polygon, the source row with the largest intersection area.
        best = joined.sort_values("_ov").groupby("_tix").tail(1).set_index("_tix")
        for col in columns:
            tgt[col] = tgt["_tix"].map(best[col])
    return tgt.drop(columns="_tix")


def _with_z(nodes: gpd.GeoDataFrame, stager: Stager) -> gpd.GeoDataFrame:
    """Join the DTM-sampled node elevations (elevation stage) onto a nodes frame.

    A node the DTM has no value for keeps no elevation: at 0 it would stand at sea level under
    buildings whose base the DTM gave. cityImage leaves it out of the sight lines' observers.
    """
    if not stager.path("nodes_z").exists():
        return nodes
    z_table = stager.load("nodes_z")[["nodeID", "z"]]
    nodes = nodes.drop(columns=["z"], errors="ignore").merge(z_table, on="nodeID", how="left")
    nodes["z"] = pd.to_numeric(nodes["z"], errors="coerce")
    if nodes["z"].isna().any():
        log.warning("elevation: %d of %d nodes have no elevation in the DTM; they are not "
                    "observers of the sight lines", int(nodes["z"].isna().sum()), len(nodes))
    return nodes


# ----------------------------------------------------------------------------
# Stages
# ----------------------------------------------------------------------------

def _clip_network_to_boundary(args, stager, nodes, edges):
    """Confine the raw network to the study area (or, absent it, the obstructions' convex hull),
    buffered by a fixed margin (``--network-clip-buffer`` metres, default 300), so the network
    never extends far beyond the analysed area. Nodes outside are dropped and only edges between
    surviving nodes are kept;
    clean_network's island removal then keeps the connected remainder. No-op when neither boundary
    is available or the expected id columns are missing.
    """
    if "nodeID" not in nodes.columns or {"u", "v"} - set(edges.columns):
        log.warning("network: cannot clip (missing nodeID/u/v columns); keeping the full place")
        return nodes, edges

    study_path = _find_raw(args, "studyArea.gpkg")
    if study_path is not None:
        poly = gpd.read_file(study_path).to_crs(args.crs).geometry.union_all()
        source = study_path.name
    elif stager.path("obstructions").exists():
        # Convex hull of the building representative points (cheap on large sets; the buffer
        # absorbs the small gap to the footprint hull).
        poly = stager.load("obstructions").geometry.representative_point().union_all().convex_hull
        source = "obstructions convex hull"
    else:
        log.info("network: no study area or obstructions to clip to; keeping the full place")
        return nodes, edges

    boundary = poly.buffer(args.network_clip_buffer)

    before = len(edges)
    nodes = nodes[nodes.geometry.within(boundary)].copy()
    kept = set(nodes["nodeID"])
    edges = edges[edges["u"].isin(kept) & edges["v"].isin(kept)].copy()
    log.info(
        "network: clipped to %s + %.0f m: %d -> %d edges",
        source, args.network_clip_buffer, before, len(edges),
    )
    return nodes, edges


# OSM 'lit' values that say a street is lit.
LIT_VALUES = ("yes", "true", "1", "24/7", "automatic")


def _lit_flag(lit: pd.Series) -> pd.Series:
    """OSM's ``lit`` as 1.0 (lit), 0.0 (any other value) or NaN (no tag)."""
    text = lit.astype("string").str.strip().str.lower()
    return text.isin(LIT_VALUES).astype(float).where(text.notna().to_numpy())


def stage_network(args, stager: Stager) -> None:
    if stager.done("nodes_network", "edges_network", "nodesDual", "edgesDual"):
        log.info("network: checkpoints present, skipping")
        return

    log.info("network: downloading pedestrian network for %s", args.query_label)
    nodes, edges = _from_osm(
        "network", pedestrian_network_from_osm, args.query, crs=args.crs,
        download_method=args.query_method, sidewalk_policy=args.sidewalk_policy,
    )
    log.info("network: sidewalk policy %s; %s", args.sidewalk_policy,
             edges.attrs.get("sidewalk_report") or "no report")
    # A dict in attrs is compared and copied at every pandas operation; it is logged, not needed.
    edges.attrs.clear()
    # clean_network joins the 'lit' texts of the segments it merges ("yes; no"), but gives a merged
    # edge the value covering most of its length in any other column: so the flag is read here, and
    # carried through the cleaning in a column of its own.
    edges["lit_flag"] = _lit_flag(edges["lit"]) if "lit" in edges.columns else np.nan

    nodes, edges = _clip_network_to_boundary(args, stager, nodes, edges)

    log.info("network: cleaning (%d nodes, %d edges)", len(nodes), len(edges))
    # fix_topology nodes an edge only where another edge meets one of its existing internal
    # vertices (a missing junction); it is vertex-restricted, so grade-separated bridge/tunnel
    # crossings — which share no coordinate with the way below — are left intact.
    nodes, edges = ci.clean_network(
        nodes, edges,
        dead_ends=False, remove_islands=True,
        same_vertices_edges=True, self_loops=True, fix_topology=True,
    )

    nodes["junctionID"] = nodes.nodeID.map(
        junctions.junctions(nodes, edges, args.junction_tolerance))
    log.info("network: %d nodes in %d junctions (tolerance %.1f m); computing their betweenness "
             "centrality", len(nodes), nodes["junctionID"].nunique(), args.junction_tolerance)
    nodes["Bc_Rd"] = nodes.nodeID.map(
        junctions.junction_centrality(nodes, edges, args.junction_tolerance))

    # Observer elevation for the sight lines; missing/negative -> ground level.
    if "z" not in nodes.columns:
        nodes["z"] = 0.0
    nodes["z"] = pd.to_numeric(nodes["z"], errors="coerce").fillna(0.0).clip(lower=0.0)

    # The class of the street an edge belongs to: a sidewalk has that of its road, which may not be in
    # the network. Every highway of the area, the same request as the network's, so from OSMnx's cache.
    highways = _from_osm(
        "network", highways_from_osm, args.query, crs=args.crs, download_method=args.query_method)
    edges["streetClass"] = street_corridors(edges, reference_roads=highways)["street_class"]
    log.info("network: %d edges have the class of their street and not their own",
             int((edges["streetClass"] != edges["highway"]).sum()))

    # The simulation reads 'lit' from the edges (street-lighting flag from OSM).
    edges["lit"] = edges["lit_flag"].fillna(0).astype(int)
    edges = edges.drop(columns="lit_flag")

    # Re-declare the CRS before saving. The dual graph is handed args.crs explicitly because
    # ci.dual_gdf takes it, but the primal frames pass through clean_network
    # and inherit whatever those preserve. Torino's shipped network was written with srs_id 99999
    # ("Undefined SRS") while its dual carried 3003, and an undeclared CRS makes the GeoPackage
    # unreadable to the simulation: the graph import fails and the run dies on an empty graph.
    # Asserting it here costs nothing and does not depend on the library's behaviour.
    nodes = nodes.set_crs(args.crs, allow_override=True)
    edges = edges.set_crs(args.crs, allow_override=True)

    log.info("network: building the dual graph")
    nodes_dual, edges_dual = ci.dual_gdf(nodes, edges, args.crs)
    nodes_dual = nodes_dual.drop(columns=["intersecting"], errors="ignore")

    stager.save("nodes_network", nodes)
    stager.save("edges_network", edges)
    stager.save("nodesDual", nodes_dual)
    stager.save("edgesDual", edges_dual)


def stage_districts(args, stager: Stager) -> None:
    if stager.done("nodes_districts"):
        log.info("districts: checkpoint present, skipping")
        return

    nodes = stager.load("nodes_network")
    edges = stager.load("edges_network")
    # The region-membership helpers (amend_nodes_membership) look nodes up by nodeID via .loc, so
    # index by nodeID: the checkpoint reload gives a plain RangeIndex, which KeyErrors as soon as a
    # small/disconnected district needs amending.
    nodes = nodes.set_index("nodeID", drop=False)
    nodes.index.name = None

    # Regions are a property of the city's whole drive network, so they may be identified over a
    # wider place (--districts-place) than the pedestrian network they are assigned to.
    if args.districts_place:
        query, method, label = args.districts_place, "OSMplace", repr(args.districts_place)
    else:
        query, method, label = args.query, args.query_method, args.query_label
    log.info("districts: downloading drive network for %s", label)
    nodes_drive, edges_drive = _from_osm(
        "districts", ci.network_from_osm, query, download_method=method, network_type="drive",
        crs=args.crs,
    )
    nodes_drive, edges_drive = ci.clean_network(
        nodes_drive, edges_drive,
        dead_ends=False, remove_islands=True,
        same_vertices_edges=False, self_loops=True, fix_topology=False,
    )

    log.info("districts: identifying regions on the drive dual graph (angular)")
    nodes_dual_drive, edges_dual_drive = ci.dual_gdf(nodes_drive, edges_drive, args.crs)
    dual_graph_drive = ci.dual_graph_from_gdf(nodes_dual_drive, edges_dual_drive)

    districts = edges_drive.copy()
    districts = ci.identify_regions_dual(dual_graph_drive, districts, weight="rad")

    column = "p_rad"
    counts = dict(districts[column].value_counts())
    to_ignore = {label for label, count in counts.items() if count <= args.district_min_size}
    kept = districts[~(districts[column].isin(to_ignore) | (districts[column] == 999999))].copy()

    # The districts tile the hull of the pedestrian nodes: every point of it is in the district of
    # the nearest drive street, so every node lies in one.
    partitions = ci.district_polygons(kept, column, nodes.union_all().convex_hull)

    log.info("districts: assigning %d partitions to the pedestrian nodes", len(partitions))
    # The pedestrian nodes take their districts here (pipeline/cityimage/districts.py), not in cityImage.
    nodes = pedestrian_districts.districts_to_nodes_from_polygons(nodes, partitions, column)
    nodes[column] = nodes[column].astype(int)
    nodes = pedestrian_districts.amend_nodes_membership(nodes, edges, column, args.district_min_size)
    nodes = pedestrian_districts.find_gateways(nodes, edges, column)

    # Java contract: integer 'district' + 0/1 'gateway' on the nodes.
    nodes["district"] = nodes[column].astype(int)
    if "gateway" in nodes.columns:
        nodes["gateway"] = nodes["gateway"].fillna(0).astype(int)

    stager.save("nodes_districts", nodes)


def stage_elevation(args, stager: Stager) -> None:
    if stager.done("nodes_z"):
        log.info("elevation: checkpoint present, skipping")
        return

    dtm_path = _find_raster(args, "DTM")
    if dtm_path is None:
        log.info("elevation: no %s_DTM raster in inputData/%s or the resources folder; "
                 "node z stays 0", args.city_name, args.city_name)
        return

    nodes = stager.load("nodes_districts") if stager.path("nodes_districts").exists() \
        else stager.load("nodes_network")

    log.info("elevation: sampling node z from %s", dtm_path.name)
    try:
        nodes, _ = ci.assign_elevations_from_rasters(nodes, None, str(dtm_path), z_col="z")
    except ImportError as e:
        log.warning("elevation: raster dependencies unavailable (%s); skipping stage", e)
        return

    stager.save("nodes_z", nodes[["nodeID", "z", "geometry"]])


# Per-edge barrier columns, those of older builds (c_barr, sep_barr) included: they are dropped from a
# shipped layer before the barriers stage writes its own.
BARRIER_EDGE_COLUMNS = ["a_rivers", "w_parks", "p_barr", "n_barr", "c_barr", "sep_barr"]


def _edges_for_barriers(args, stager: Stager) -> gpd.GeoDataFrame:
    """The network the barriers are integrated into.

    The staged network when there is one; otherwise the city's shipped ``<City>_edges.gpkg``,
    so a built city can re-run this stage alone and keep its ``edgeID``s.
    """
    if stager.path("edges_network").exists():
        return stager.load("edges_network")
    shipped = args.resources_dir / f"{args.city_name}_edges.gpkg"
    if not shipped.exists():
        raise SystemExit(f"barriers: no network checkpoint and no {shipped.name}; "
                         "run the network stage first")
    log.info("barriers: no network checkpoint; integrating into the shipped %s", shipped.name)
    edges = _parse_list_columns(gpd.read_file(shipped)).set_crs(args.crs, allow_override=True)
    return edges.drop(columns=BARRIER_EDGE_COLUMNS, errors="ignore")


def stage_barriers(args, stager: Stager) -> None:
    if stager.done("barriers", "edges_barriers"):
        log.info("barriers: checkpoints present, skipping")
        return

    edges = _edges_for_barriers(args, stager)

    log.info("barriers: downloading barrier features for %s", args.query_label)
    barriers = _from_osm(
        "barriers", ci.barriers_from_osm, args.query, download_method=args.query_method, crs=args.crs,
        include_primary=True, include_secondary=False,
    )
    parks = street_barriers.park_barriers(_from_osm(
        "barriers", ci.features_from_osm, args.query, {"leisure": "park"},
        download_method=args.query_method, crs=args.crs,
    ))
    barriers = pd.concat([barriers, parks], ignore_index=True)
    # The axes of the rivers and canals, which tell what banks go together, and the water surfaces.
    water = _from_osm(
        "barriers", ci.features_from_osm, args.query,
        {"waterway": ["river", "canal"], "natural": "water"},
        download_method=args.query_method, crs=args.crs,
    )
    # OSM gives a river whole, far beyond the study area: only its water's edge here is looked at.
    envelope = edges.union_all().envelope.buffer(50)
    is_water = barriers["barrier_type"] == "water"
    barriers = pd.concat(
        [barriers[~is_water], gpd.clip(barriers[is_water], envelope)], ignore_index=True)
    lines = water.geom_type.isin(["LineString", "MultiLineString"])
    pieces = int((barriers["barrier_type"] == "water").sum())
    barriers = street_barriers.one_barrier_per_reach(barriers, water[lines])
    log.info("barriers: %d pieces of water's edge are %d barriers, both banks of a reach being one",
             pieces, int((barriers["barrier_type"] == "water").sum()))
    surfaces = water.geometry[water.geom_type.isin(["Polygon", "MultiPolygon"])]
    barriers = barriers.reset_index(drop=True)
    barriers["barrierID"] = barriers.index.astype(int)
    # Java (Environment.generateBarriersMap) reads the barrier kind from a 'type' column, cityImage
    # from 'barrier_type'.
    barriers["type"] = barriers["barrier_type"]

    # Clip to the study area (+ margin) so barrier-edge integration stays local.
    whole = barriers.geometry
    barriers = gpd.clip(barriers, envelope)
    whole = whole.loc[barriers.index].values
    barriers = barriers.reset_index(drop=True)
    barriers["barrierID"] = barriers.index.astype(int)

    log.info("barriers: integrating %d barriers into the edges", len(barriers))
    barriers_within = barriers[barriers.intersects(envelope)]

    # The streets take their barriers here (pipeline/cityimage/barriers.py), not in cityImage.
    edges = street_barriers.along_water(
        edges, barriers_within, limit=args.along_water_limit, water_surfaces=surfaces)
    # Park membership polygonises each outline, and a ring the clip cut open yields no polygon.
    whole_within = barriers_within.set_geometry(
        gpd.GeoSeries(whole, index=barriers.index, crs=barriers.crs).loc[barriers_within.index])
    edges = street_barriers.along_within_parks(edges, whole_within)
    edges["p_barr"] = edges["a_rivers"] + edges["w_parks"]
    edges["p_barr"] = edges["p_barr"].apply(lambda barrier_ids: list(set(barrier_ids)))

    negative = barriers_within[barriers_within["barrier_type"].isin(["railway", "road"])]
    edges["n_barr"] = street_barriers.barriers_along(edges, negative, offset=25)

    stager.save("barriers", barriers)
    stager.save("edges_barriers", edges)


# OSM tags matching the vocabulary the Java activity module classifies into purposes
# (pedsim.activity.agents.ActivityPurpose): presence-only keys shop/leisure/tourism/
# sport/office plus value-bearing amenity. Keep the tag *columns* under these exact
# names — PoiClassifier reads them as-is.
ACTIVITY_POI_TAGS = {
    "amenity": True, "shop": True, "leisure": True,
    "tourism": True, "sport": True, "office": True,
}
POI_TAG_COLUMNS = ("amenity", "shop", "leisure", "tourism", "sport", "office")


def stage_pois(args, stager: Stager) -> None:
    if stager.done("pois"):
        log.info("pois: checkpoint present, skipping")
        return

    log.info("pois: downloading activity POIs for %s", args.query_label)
    pois = _from_osm(
        "pois", ci.features_from_osm, args.query, ACTIVITY_POI_TAGS,
        download_method=args.query_method, crs=args.crs,
    )
    if pois is None or pois.empty:
        log.warning("pois: no tagged features found; the activity module will fall back "
                    "to census workplace/night weights")
        return

    pois = pois[pois.geometry.notna() & ~pois.geometry.is_empty].copy()
    # One point per POI: the Java side snaps each feature to its nearest network node,
    # so a representative point is enough and keeps the layer small.
    pois["geometry"] = pois.geometry.representative_point()

    keep = [c for c in POI_TAG_COLUMNS if c in pois.columns]
    extra = [c for c in ("name",) if c in pois.columns]
    pois = pois[keep + extra + ["geometry"]].reset_index(drop=True)
    # Drop features carrying none of the recognised tags (they cannot classify).
    pois = pois[pois[keep].notna().any(axis=1)].reset_index(drop=True)
    pois["poiID"] = pois.index.astype(int)

    log.info("pois: %d tagged features kept", len(pois))
    stager.save("pois", pois)


def _find_official(args) -> Path | None:
    """Official footprints layer: <City>_officialBuildings.gpkg (legacy: detailedBuildings)."""
    return _find_raw(args, "officialBuildings.gpkg") or _find_raw(args, "detailedBuildings.gpkg")


def _normalise_official_heights(buildings):
    """Convert an official layer's absolute volume elevations to cityImage's convention.

    Some official 3D building layers store *absolute* elevations: ``Z_MAX_VOL`` = roof
    elevation above sea level and ``Z_MIN_VOL`` = ground elevation above sea level (often
    also copied into 'height'/'base'). cityImage instead expects 'height' = the above-ground
    height and 'base' = the ground elevation, and places the roof at ``height + base``.
    Passing the absolute roof elevation as 'height' models a building at roughly its
    roof-elevation *height* (e.g. a 22 m building on 25 m ground becomes a ~47 m tower on the
    ground), which massively over-occludes the 3D sight lines. When the absolute extents are
    present, derive the above-ground height from them. Idempotent: recomputing from the
    (retained) Z_MAX_VOL/Z_MIN_VOL columns always yields the same result, so it also repairs
    caches written before this fix.
    """
    cols = {c.lower(): c for c in buildings.columns}
    zmax, zmin = cols.get("z_max_vol"), cols.get("z_min_vol")
    if zmax is None or zmin is None:
        return buildings
    ground = pd.to_numeric(buildings[zmin], errors="coerce")
    height = (pd.to_numeric(buildings[zmax], errors="coerce") - ground).clip(lower=0)
    buildings = buildings.copy()
    buildings["base"] = ground
    buildings["height"] = height
    log.info("buildings: official layer stores absolute elevations; using above-ground "
             "height = Z_MAX_VOL - Z_MIN_VOL (median %.1f m, ground base median %.1f m)",
             height.median(), ground.median())
    return buildings


def _assign_building_heights(buildings, args, heights_path, dtm_path, surface_path):
    """Height / base cascade (OSM height tags are NOT used): existing height/base ->
    <City>_buildingHeights.gpkg (overlap) -> DEM/DSM + DTM rasters. The DTM (terrain)
    supplies the ground 'base'; the surface model (DSM, often shipped as "DEM") supplies
    above-ground heights."""
    if heights_path is not None and _column_unset(buildings, "height"):
        log.info("buildings: assigning heights from %s (overlap join)", heights_path.name)
        heights = gpd.read_file(heights_path).to_crs(args.crs)
        # 'base' is optional in the layer: without it the bases are NaN, left for the DTM.
        buildings = ci.assign_building_heights_from_other_gdf(
            buildings, heights, args.crs, min_overlap=0.30
        )

    # Non-destructive: footprints outside the raster extent keep their rows with NaN.
    want_height = _column_unset(buildings, "height") and surface_path is not None
    want_base = _column_unset(buildings, "base")
    if dtm_path and (want_height or want_base):
        surface = str(surface_path) if want_height else None
        log.info("buildings: assigning %s from %s%s",
                 "base + height" if want_height else "terrain base",
                 dtm_path.name,
                 f" + {surface_path.name}" if want_height else "")
        try:
            _, buildings = ci.assign_elevations_from_rasters(
                None, buildings, str(dtm_path), surface_path=surface
            )
        except ImportError as e:
            log.warning("buildings: raster dependencies unavailable (%s)", e)

    if _column_unset(buildings, "height"):
        log.warning(
            "buildings: no official heights, no %s_buildingHeights.gpkg, and no DEM/DTM "
            "pair; sight lines will be skipped",
            args.city_name,
        )
    return buildings


def _select_analysis_buildings(obstructions, args):
    """The subset of obstructions actually analysed and shipped as <City>_buildings.gpkg.

    A building belongs to the analysis when its representative point falls inside the
    user-supplied <City>_studyArea.gpkg, or, absent that, within --analysis-radius of the
    obstructions' union centroid. With neither, every obstruction is analysed (the scores
    then degenerate to the whole-place behaviour). buildingID is inherited from the
    obstructions, so a building keeps the same ID in both layers.
    """
    points = obstructions.geometry.representative_point()

    study_path = _find_raw(args, "studyArea.gpkg")
    if study_path is not None:
        area = gpd.read_file(study_path).to_crs(args.crs)
        subset = obstructions[points.within(area.geometry.union_all())].copy()
        log.info("buildings: %d/%d obstructions inside study area %s",
                 len(subset), len(obstructions), study_path.name)
    elif args.analysis_radius:
        centre = obstructions.geometry.union_all().centroid
        core = centre.buffer(args.analysis_radius)
        subset = obstructions[points.within(core)].copy()
        log.info("buildings: %d/%d obstructions within %.0f m of the union centroid",
                 len(subset), len(obstructions), args.analysis_radius)
    else:
        log.info("buildings: no study area or --analysis-radius; analysing all obstructions")
        return _drop_small_buildings(obstructions.copy(), args)

    if subset.empty:
        log.warning("buildings: analysis area selected 0 buildings; "
                    "falling back to all obstructions")
        subset = obstructions.copy()
    return _drop_small_buildings(subset, args)


def _drop_small_buildings(buildings, args):
    """Analysed buildings at least --min-building-area square metres in footprint. The rest stay
    in the obstructions, where they still occlude; they are only not scored or targeted."""
    if not args.min_building_area:
        return buildings
    kept = buildings[buildings.geometry.area >= args.min_building_area].copy()
    log.info("buildings: %d/%d analysed buildings of at least %.0f m2 (the rest only occlude)",
             len(kept), len(buildings), args.min_building_area)
    return kept


def _load_or_build_obstructions(args):
    """Obstructions = the full context set (occluders + neighbourhood the scores sample).

    Reused from ``inputData/<City>/<City>_obstructions.gpkg`` when already present, so later
    runs skip the OSM/official regeneration; otherwise built from the official footprints
    (<City>_officialBuildings.gpkg) or OSM, given land use / DMA and the height / base
    cascade, then written there as a durable, reusable input.
    """
    obs_path = args.raw_dir / f"{args.city_name}_obstructions.gpkg"
    if obs_path.exists():
        log.info("buildings: reusing obstructions from %s (skipping regeneration)", obs_path.name)
        obstructions = _parse_list_columns(gpd.read_file(obs_path).to_crs(args.crs))
        # Repair caches whose 'height' is an absolute roof elevation (see the helper).
        obstructions = _normalise_official_heights(obstructions)
        if "buildingID" not in obstructions.columns:
            obstructions = obstructions.reset_index(drop=True)
            obstructions["buildingID"] = obstructions.index.astype(int)
        if "area" not in obstructions.columns:
            obstructions["area"] = obstructions.geometry.area
        return obstructions

    dtm_path = _find_raster(args, "DTM")
    surface_path = _find_raster(args, "DEM") or _find_raster(args, "DSM")
    official_path = _find_official(args)
    heights_path = _find_raw(args, "buildingHeights.gpkg")

    # OSM buildings are always the land-use / DMA donor over the whole obstruction extent:
    # cityImage's classifier is OSM-vocabulary-specific, so DMA is derived here whether
    # or not official footprints are supplied.
    log.info("buildings: downloading OSM buildings for %s", args.query_label)
    osm = _from_osm(
        "buildings", ci.buildings_from_osm, args.query, download_method=args.query_method,
        crs=args.crs, min_area=200,
    )
    osm = ci.multipolygons_to_polygons(osm)
    log.info("buildings: deriving land uses (raw -> OSM groups -> DMA)")
    # A building whose tags say nothing about its use is residential: most homes in OSM are a bare
    # building=yes, and the simulation finds where people live from the DMA class 'live'.
    osm = ci.raw_land_uses_from_osm(osm, default="residential")
    osm = ci.classify_raw_land_uses_into_osm_groups(osm)
    osm = ci.classify_land_uses_into_dmas(osm)

    if official_path is not None:
        # Official dataset: its geometries are the authoritative footprints and its own
        # 'height'/'base' columns (when present) are kept. Land use / DMA are borrowed
        # from the OSM buildings by largest overlap.
        log.info("buildings: using official footprints from %s as obstructions",
                 official_path.name)
        obstructions = gpd.read_file(official_path).to_crs(args.crs)
        obstructions = ci.multipolygons_to_polygons(obstructions)
        obstructions = obstructions[
            obstructions.geometry.notna() & ~obstructions.geometry.is_empty
        ].copy()
        obstructions = _assign_by_largest_overlap(obstructions, osm, ["land_uses", "DMA"], args.crs)
        obstructions = _normalise_official_heights(obstructions)
    else:
        # OSM footprints carry their land use / DMA directly. OSM height tags are
        # intentionally discarded: heights come only from a heights layer or rasters.
        obstructions = osm.drop(columns=[c for c in ("height", "base") if c in osm.columns])

    obstructions = obstructions.reset_index(drop=True)
    obstructions["buildingID"] = obstructions.index.astype(int)
    obstructions["area"] = obstructions.geometry.area

    # Heights on the whole obstructions set: the analysed subset inherits them, and the
    # occluders need heights for the 3D sight lines.
    obstructions = _assign_building_heights(obstructions, args, heights_path, dtm_path, surface_path)

    # Durable, reusable copy in inputData so later runs skip regeneration.
    _stringify_list_columns(obstructions).to_file(obs_path, driver="GPKG")
    log.info("buildings: obstructions written to %s (%d features)", obs_path.name, len(obstructions))
    return obstructions


def stage_buildings(args, stager: Stager) -> None:
    if stager.done("buildings_analysed", "obstructions"):
        log.info("buildings: checkpoints present, skipping")
        return

    # This stage needs no network, so it runs first: its obstructions define the extent the
    # network stage clips to. The structural score (which needs the edges) is deferred to the
    # landmarks stage.
    obstructions = _load_or_build_obstructions(args)

    # Analysed buildings: the subset (study area / radius) whose landmark scores are later
    # computed against the full obstructions, so boundary buildings keep a complete neighbourhood.
    buildings = _select_analysis_buildings(obstructions, args)

    stager.save("obstructions", obstructions)
    stager.save("buildings_analysed", buildings)


# The lowest building a sight line targets, in metres above ground.
MIN_TARGET_HEIGHT_M = 3.0


def _node_junctions(args, stager: Stager) -> pd.Series:
    """The junction of each node of the staged network, by ``nodeID``."""
    nodes = stager.load("nodes_network")
    if "junctionID" in nodes.columns:
        return nodes.set_index("nodeID")["junctionID"]
    return junctions.junctions(nodes, stager.load("edges_network"), args.junction_tolerance)


def stage_sightlines(args, stager: Stager) -> None:
    if stager.done("sight_lines"):
        log.info("sightlines: checkpoint present, skipping")
        return

    buildings = stager.load("buildings_analysed")
    if "height" not in buildings.columns or buildings["height"].isna().all():
        log.warning("sightlines: no building heights available; skipping stage")
        return

    nodes = stager.load("nodes_districts") if stager.path("nodes_districts").exists() \
        else stager.load("nodes_network")
    nodes = _with_z(nodes, stager)
    edges = stager.load("edges_network")

    buildings = buildings[pd.to_numeric(buildings["height"], errors="coerce").notna()].copy()
    buildings["height"] = buildings["height"].astype(float)
    targets = buildings[buildings["height"] >= MIN_TARGET_HEIGHT_M]

    # Occluders: the full obstructions set (with heights) so sight lines to boundary
    # targets are not spuriously unobstructed. Rows without a height cannot occlude in 3D.
    obstructions = stager.load("obstructions")
    obstructions = obstructions[
        pd.to_numeric(obstructions["height"], errors="coerce").notna()
    ].copy()
    obstructions["height"] = obstructions["height"].astype(float)

    # A distance cap (0 disables it) bounds candidate pairs: sight lines longer than this
    # are dominated by rare, mostly-obstructed lines that account for most of the runtime.
    max_distance = args.max_sightline_distance if args.max_sightline_distance > 0 else None
    log.info("sightlines: computing 3D sight lines (%d nodes x %d targets, %d occluders, "
             "max distance %s) — this can take a while",
             len(nodes), len(targets), len(obstructions),
             f"{max_distance:.0f} m" if max_distance else "uncapped")
    # All our height sources (OSM tags, official layer, DEM-DTM) are above-ground heights;
    # 'base' (when the DTM provided it) carries the terrain elevation under the footprint.
    # compute_3d_sight_lines treats height as above-ground and adds it to base internally.
    start = time.perf_counter()
    sight_lines = ci.compute_3d_sight_lines(
        nodes, targets, obstructions,
        distance_along=200, min_observer_target_distance=300,
        max_observer_target_distance=max_distance,
        # cityImage drops targets under its own min_target_height (5 m by default) whatever the
        # caller selected; pass ours so the 3-5 m buildings selected above stay targets.
        min_target_height=MIN_TARGET_HEIGHT_M,
        num_workers=args.workers,
        verbose=True,
    )
    elapsed = time.perf_counter() - start
    log.info("sightlines: compute_3d_sight_lines wall time %.1f s (%.2f h), "
             "%d sight lines", elapsed, elapsed / 3600, len(sight_lines))
    if sight_lines.empty:
        log.warning("sightlines: no visible sight lines found")
    stager.save("sight_lines", sight_lines)

    # Persist a small completion record next to the checkpoint. The per-run console log is
    # truncated each launch, so this is what proves - after the fact - that compute_3d_sight_lines
    # returned and the merge/save completed (its presence + counts, not just the .gpkg existing).
    meta = {
        "created": datetime.now().astimezone().isoformat(timespec="seconds"),
        "wall_time_s": round(elapsed, 1),
        "wall_time_h": round(elapsed / 3600, 3),
        "n_sight_lines": int(len(sight_lines)),
        "n_observers_in": int(len(nodes)),
        "distinct_observers": (
            int(sight_lines["nodeID"].nunique()) if "nodeID" in sight_lines.columns else None
        ),
        "n_targets": int(len(targets)),
        "n_obstructions": int(len(obstructions)),
        "max_sightline_distance_m": (
            args.max_sightline_distance if args.max_sightline_distance > 0 else None
        ),
    }
    meta_path = stager.path("sight_lines").with_suffix(".meta.json")
    meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    log.info("sightlines: wrote completion record %s (%d sight lines)",
             meta_path.name, len(sight_lines))


def stage_landmarks(args, stager: Stager) -> None:
    if stager.done("landmarks"):
        log.info("landmarks: checkpoint present, skipping")
        return

    buildings = stager.load("buildings_analysed")
    obstructions = stager.load("obstructions")
    edges = stager.load("edges_network")

    # Structural component: computed here (not in the buildings stage) because it needs the edges.
    # The analysed buildings are scored against the full obstructions, so the 2d visibility /
    # neighbour terms are not truncated at the study-area boundary.
    # The 2D advance-visibility isovist is CPU-bound and per-building; run it across most of
    # the cores (it is the slow part of this stage) — the result is worker-count independent.
    import multiprocessing
    struct_workers = max(1, multiprocessing.cpu_count() - 1)
    log.info("landmarks: structural component (%d analysed vs %d obstructions, %d workers)",
             len(buildings), len(obstructions), struct_workers)
    start = time.perf_counter()
    buildings = ci.structural_score(
        buildings, obstructions, edges,
        advance_vis_expansion_distance=300, neighbours_radius=150,
        workers=struct_workers,
    )
    log.info("landmarks: structural component done in %.1f s", time.perf_counter() - start)

    sight_lines = None
    if stager.path("sight_lines").exists():
        # A building seen from a junction counts once, not once per corner.
        every_line = stager.load("sight_lines")
        sight_lines = junctions.one_line_per_junction(every_line, _node_junctions(args, stager))
        log.info("landmarks: visibility component (%d sight lines, one per junction and building, "
                 "of %d)", len(sight_lines), len(every_line))
    else:
        log.info("landmarks: visibility component (no sight lines)")
    buildings = ci.visibility_score(buildings, sight_lines=sight_lines, method="combined",
                                    edges_gdf=edges)

    log.info("landmarks: cultural component (historic elements from OSM)")
    # A place with no historic features comes back empty and scores 0; a failed download raises
    # once the retries are spent, rather than silently scoring every building 0.
    historic = _from_osm(
        "landmarks", ci.features_from_osm, args.query, {"historic": True},
        download_method=args.query_method, crs=args.crs,
    )
    if historic is not None and historic.empty:
        log.info("landmarks: no historic features in OSM for this place; cultural score = 0")
        historic = None
    buildings = ci.cultural_score(buildings, historic_elements_gdf=historic)

    # Pragmatic = land-use entropy in a search radius. Computed over the full obstructions
    # (which carry land_uses) so a boundary building still sees all its neighbours, then the
    # 'prag' value is mapped back onto the analysed buildings by buildingID.
    log.info("landmarks: pragmatic component (entropy over the obstructions)")
    obstructions = ci.pragmatic_score(obstructions, search_radius=200)
    buildings["prag"] = buildings["buildingID"].map(
        obstructions.set_index("buildingID")["prag"]
    )

    log.info("landmarks: global and local scores")
    # PedSimCity-specific weights; they deliberately differ from the cityImage defaults.
    global_index_weights = {
        "3dvis": 0.50, "fac": 0.30, "height": 0.20,
        "area": 0.30, "2dvis": 0.30, "neigh": 0.20, "road": 0.20,
    }
    global_component_weights = {"vScore": 0.45, "sScore": 0.25, "cScore": 0.10, "pScore": 0.20}
    local_index_weights = {
        "3dvis": 0.50, "fac": 0.30, "height": 0.20,
        "area": 0.40, "2dvis": 0.00, "neigh": 0.30, "road": 0.30,
    }
    # No visual component at the local level (as in the notebooks' local weighting).
    local_component_weights = {"vScore": 0.00, "sScore": 0.45, "cScore": 0.10, "pScore": 0.45}

    buildings = ci.score_buildings_global(
        buildings,
        index_weights=global_index_weights,
        component_weights=global_component_weights,
    )
    buildings = ci.score_buildings_local(
        buildings,
        index_weights=local_index_weights,
        component_weights=local_component_weights,
        rescaling_radius=args.local_radius,
    )

    # Java contract: a scalar 'land_use' string per building.
    if "land_use" not in buildings.columns and "land_uses" in buildings.columns:
        buildings["land_use"] = buildings["land_uses"].apply(
            lambda uses: uses[0] if isinstance(uses, (list, tuple)) and uses else "unclassified"
        )

    stager.save("landmarks", buildings)


# ----------------------------------------------------------------------------
# Final assembly: write the files the Java simulation reads
# ----------------------------------------------------------------------------

def _write_output(gdf: gpd.GeoDataFrame, path) -> None:
    """Write ``gdf`` as the only layer of the GeoPackage at ``path``.

    Writing a GeoPackage replaces the layer of the same name and keeps any other layer in the
    file, and the Java importer reads every layer of a file into one. A resource shipped under a
    different layer name would survive a rebuild beside the new one, so the file is removed first.
    """
    Path(path).unlink(missing_ok=True)
    gdf.to_file(path, driver="GPKG")
    WRITTEN.append(Path(path))


# The outputs this run wrote, for the provenance file.
WRITTEN: list[Path] = []


def finalize(args, stager: Stager) -> None:
    out = args.resources_dir
    prefix = out / args.city_name

    # Every output below is written from its own checkpoint, so a run that staged a single
    # stage writes that one layer and leaves the rest of the city untouched. Only the network
    # block needs its checkpoint present; without it the city keeps the network files it
    # already has. Returning early here instead made adding one layer to an already-built
    # city impossible without re-running (and overwriting) the network.
    if stager.path("nodes_network").exists():
        nodes = stager.load("nodes_districts") if stager.path("nodes_districts").exists() \
            else stager.load("nodes_network")
        nodes = _with_z(nodes, stager)
        edges = stager.load("edges_barriers") if stager.path("edges_barriers").exists() \
            else stager.load("edges_network")

        _stringify_list_columns(nodes).pipe(_write_output, f"{prefix}_nodes.gpkg")
        _stringify_list_columns(edges).pipe(_write_output, f"{prefix}_edges.gpkg")

        if stager.path("nodesDual").exists() and stager.path("edgesDual").exists():
            stager.load("nodesDual").pipe(_stringify_list_columns) \
                .pipe(_write_output, f"{prefix}_nodesDual.gpkg")
            stager.load("edgesDual").pipe(_stringify_list_columns) \
                .pipe(_write_output, f"{prefix}_edgesDual.gpkg")
    elif stager.path("edges_barriers").exists():
        log.info("finalize: no network checkpoint staged; rewriting only %s_edges.gpkg, "
                 "with the barrier columns this run computed", args.city_name)
        stager.load("edges_barriers").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_edges.gpkg")
    else:
        log.info("finalize: no network checkpoint staged; keeping the existing network files "
                 "and writing only the layers staged in this run")

    if stager.path("barriers").exists():
        stager.load("barriers").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_barriers.gpkg")

    # The landmarks checkpoint is the full buildings layer with landmark scores; the
    # Java reader expects it as <City>_buildings.gpkg.
    if stager.path("landmarks").exists():
        stager.load("landmarks").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_buildings.gpkg")
    elif stager.path("buildings_analysed").exists():
        # No landmark stage yet: still ship the analysed buildings (DMA, use tags);
        # the sim runs with landmark navigation disabled.
        stager.load("buildings_analysed").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_buildings.gpkg")

    if stager.path("obstructions").exists():
        stager.load("obstructions").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_obstructions.gpkg")

    if stager.path("pois").exists():
        stager.load("pois").pipe(_stringify_list_columns) \
            .pipe(_write_output, f"{prefix}_POIs.gpkg")

    if stager.path("sight_lines").exists():
        sight_lines = stager.load("sight_lines")
        if not sight_lines.empty:
            from shapely import force_2d
            if stager.path("nodes_network").exists():
                sight_lines = junctions.seen_from_junction(sight_lines, _node_junctions(args, stager))
            sight_lines = sight_lines.copy()
            sight_lines["geometry"] = force_2d(sight_lines.geometry.values)
            keep = [c for c in ("buildingID", "nodeID", "length", "geometry")
                    if c in sight_lines.columns]
            _write_output(sight_lines[keep], f"{prefix}_sight_lines2D.gpkg")

    log.info("final outputs written to %s with prefix %s_*", out, args.city_name)

    inputs = [_find_raster(args, kind) for kind in ("DTM", "DEM", "DSM")]
    inputs += [_find_official(args)] + [
        _find_raw(args, suffix)
        for suffix in ("studyArea.gpkg", "extent.gpkg", "buildingHeights.gpkg")]
    inputs += [args.raw_dir / f"{args.city_name}_obstructions.gpkg", args.raw_dir / CONFIG_NAME]
    written = provenance.write_preparation(args, stager.dir, inputs, WRITTEN, args.computed_stages)
    log.info("provenance written to %s", written)


# ----------------------------------------------------------------------------
# Entry point
# ----------------------------------------------------------------------------

CONFIG_NAME = "prep_config.json"


def _load_config(raw_dir: Path) -> dict:
    config_path = raw_dir / CONFIG_NAME
    if not config_path.exists():
        return {}
    try:
        return json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        log.warning("could not read %s (%s); ignoring it", config_path, e)
        return {}


def _save_config(args) -> None:
    """Persist the city's identity so stage re-runs don't re-ask (and can't mismatch)."""
    config_path = args.raw_dir / CONFIG_NAME
    config = {
        "place": args.place,
        "epsg": args.epsg,
        "download_method": args.download_method,
    }
    if args.districts_place:
        config["districts_place"] = args.districts_place
    for option in SAVED_OPTIONS:
        config[option] = getattr(args, option)
    config_path.write_text(json.dumps(config, indent=2), encoding="utf-8")


# How the network and the analysed buildings are shaped, part of a city's identity like its place:
# a rebuild that silently fell back to a default here would change every node, edge or landmark.
# CLI wins, then prep_config.json, then these defaults.
SAVED_OPTIONS = {
    "network_clip_buffer": 300.0,
    "min_building_area": 0.0,
    "sidewalk_policy": "sidewalks",
    "junction_tolerance": junctions.JUNCTION_M,
    "along_water_limit": street_barriers.ALONG_WATER_M,
}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--city", required=True,
                        help="city name: the folder under inputData/ (raw material) and "
                             "src/main/resources/ (outputs), and the <City>_* file prefix")
    parser.add_argument("--place", default=None,
                        help="OSM query for the study area, e.g. 'Torino, Italy' "
                             f"(optional once {CONFIG_NAME} exists in inputData/<City>)")
    parser.add_argument("--epsg", default=None, type=int,
                        help="projected CRS for the city, e.g. 3003 "
                             f"(optional once {CONFIG_NAME} exists in inputData/<City>)")
    parser.add_argument("--download_method", default=None,
                        help="cityImage download method (default OSMplace)")
    parser.add_argument("--overpass-url", default=None,
                        help="Overpass API endpoint for every OSM download, e.g. "
                             "https://maps.mail.ru/osm/tools/overpass/api (default: OSMnx's, "
                             "overpass-api.de, only one of whose addresses the University "
                             "network reaches)")
    parser.add_argument("--districts-place", default=None,
                        help="OSM place whose drive network the districts are identified on, "
                             "e.g. 'Greater London, UK' (default: the study area itself)")
    parser.add_argument("--district-min-size", type=int, default=20,
                        help="minimum edges per district partition (default 20)")
    parser.add_argument("--local-radius", type=float, default=800.0,
                        help="rescaling radius for local landmark scores (default 800)")
    parser.add_argument("--analysis-radius", type=float, default=None,
                        help="radius in metres from the obstructions' union centroid that "
                             "delimits the analysed buildings when no <City>_studyArea.gpkg "
                             "is supplied (default: analyse the whole place)")
    parser.add_argument("--network-clip-buffer", type=float, default=None,
                        help="margin in metres kept around the study area / obstructions hull when "
                             f"clipping the network (default 300; saved in {CONFIG_NAME})")
    parser.add_argument("--sidewalk-policy", default=None,
                        choices=SIDEWALK_POLICIES,
                        help="how separately mapped sidewalks and road centrelines are reconciled "
                             "(walkscape's sidewalk_policy): sidewalks drops a centreline whose "
                             "sidewalks are drawn as walkways; centrelines drops the sidewalks "
                             f"(default sidewalks; saved in {CONFIG_NAME})")
    parser.add_argument("--junction-tolerance", type=float, default=None,
                        help="largest distance in metres between two nodes of one junction, for the "
                             "centrality of the junctions and what is seen from them; the network "
                             "keeps its nodes (default 15, 0 takes each node as a junction; saved "
                             f"in {CONFIG_NAME})")
    parser.add_argument("--along-water-limit", type=float, default=None,
                        help="how far from the water, in metres, the first street on each side can "
                             f"be and count as along it (default 100; saved in {CONFIG_NAME})")
    parser.add_argument("--min-building-area", type=float, default=None,
                        help="smallest footprint, in m2, among the analysed buildings (landmark "
                             "scores and sight-line targets); smaller ones only occlude "
                             f"(default 0, all; saved in {CONFIG_NAME})")
    parser.add_argument("--workers", type=int, default=None,
                        help="parallel workers for the sight lines (default cpu/2)")
    parser.add_argument("--max-sightline-distance", type=float, default=2000.0,
                        help="maximum observer-target distance in metres for the 3D sight "
                             "lines (default 2000). Pairs farther apart are not considered: "
                             "in a dense city they are dominated by long, mostly-obstructed "
                             "lines that account for the bulk of the runtime. Pass 0 to "
                             "disable the cap and consider all pairs (much slower).")
    parser.add_argument("--stages", default="all",
                        help=f"comma-separated subset of {','.join(STAGES)} (default all)")
    parser.add_argument("--force", action="store_true",
                        help="recompute stages even when checkpoints exist")
    args = parser.parse_args(argv)

    args.city_name = args.city
    args.raw_dir = paths.raw_dir(args.city_name)
    args.resources_dir = paths.resources_dir(args.city_name)

    # City identity: CLI wins, then the saved per-city config; saved back for stage re-runs.
    config = _load_config(args.raw_dir)
    args.place = args.place or config.get("place")
    args.epsg = args.epsg or config.get("epsg")
    args.download_method = args.download_method or config.get("download_method") or "OSMplace"
    args.districts_place = args.districts_place or config.get("districts_place")
    for option, default in SAVED_OPTIONS.items():
        if getattr(args, option) is None:
            setattr(args, option, config.get(option, default))
    if args.sidewalk_policy not in SIDEWALK_POLICIES:
        # keep_both, the sidewalks beside the centreline, is no longer a network we build.
        log.warning("sidewalk_policy %s is not offered any more: using %s",
                    args.sidewalk_policy, SAVED_OPTIONS["sidewalk_policy"])
        args.sidewalk_policy = SAVED_OPTIONS["sidewalk_policy"]
    gone = [option for option in ("consolidate_network", "remove_dead_ends") if config.get(option)]
    if gone:
        log.warning("%s: not offered any more; nodes are not merged and dead ends are kept",
                    ", ".join(gone))
    extent_path = _find_raw(args, "extent.gpkg")
    if (not args.place and extent_path is None) or not args.epsg:
        parser.error(
            f"--epsg, and --place or a {args.city_name}_extent.gpkg, are required on the first "
            f"run (no {CONFIG_NAME} in {args.raw_dir})"
        )
    _save_config(args)
    log.info("saved options: %s",
             ", ".join(f"{option}={getattr(args, option)}" for option in SAVED_OPTIONS))

    args.crs = f"EPSG:{args.epsg}"
    if extent_path is not None:
        extent = gpd.read_file(extent_path)
        if extent.crs is None:
            extent = extent.set_crs(args.crs)
        args.query = extent.to_crs("EPSG:4326").geometry.union_all()
        args.query_method = "polygon"
        args.query_label = extent_path.name
    else:
        args.query = args.place
        args.query_method = args.download_method
        args.query_label = repr(args.place)
    if args.workers is None:
        import multiprocessing
        args.workers = max(1, multiprocessing.cpu_count() // 2)

    requested = STAGES if args.stages == "all" else tuple(
        s.strip() for s in args.stages.split(",") if s.strip()
    )
    unknown = set(requested) - set(STAGES)
    if unknown:
        parser.error(f"unknown stages: {sorted(unknown)}; valid: {STAGES}")
    args.run_stages = requested
    return args


def _downstream(stage: str) -> list[str]:
    """Every stage that reads, directly or not, what ``stage`` writes."""
    found = []
    for child in STAGE_DOWNSTREAM[stage]:
        for name in (child, *_downstream(child)):
            if name not in found:
                found.append(name)
    return found


def _checkpoint_times(stager: Stager, stage: str) -> tuple:
    """Modification times of a stage's checkpoints (None where absent)."""
    return tuple(
        path.stat().st_mtime_ns if path.exists() else None
        for path in (stager.path(name) for name in STAGE_CHECKPOINTS[stage])
    )


def _invalidate_downstream(args, stager: Stager, stage: str) -> None:
    """Delete the checkpoints (and checkpoint-only shipped files) of the stages downstream of a
    stage that has just written new checkpoints. A downstream stage later in this run recomputes
    from the fresh input; one not in this run is left missing, and finalize ships what is
    consistent."""
    for child in _downstream(stage):
        stale = [stager.path(name) for name in STAGE_CHECKPOINTS[child]]
        if child == "sightlines":
            stale.append(stager.path("sight_lines").with_suffix(".meta.json"))
        stale += [args.resources_dir / f"{args.city_name}{suffix}"
                  for suffix in STAGE_RESOURCES.get(child, ())]
        removed = [path for path in stale if path.exists()]
        for path in removed:
            path.unlink()
        provenance.forget_stages(stager.dir, [child])
        if removed and child not in args.run_stages:
            log.warning("%s is recomputed, so the %s output from the previous run is removed: "
                        "re-run --stages %s to rebuild it", stage, child, child)
        elif removed:
            log.info("%s is recomputed: removed the previous %s checkpoints", stage, child)


def main(argv=None) -> int:
    args = parse_args(argv)
    stager = Stager(args.raw_dir / "prep_staging", args.force)
    if args.overpass_url:
        import osmnx as ox
        ox.settings.overpass_url = args.overpass_url
        # OSMnx waits for a free slot by reading <endpoint>/status. Mirrors often serve no parsable
        # status (an error page), and OSMnx then sleeps 60 s before every request.
        ox.settings.overpass_rate_limit = False
        log.info("OSM downloads from %s (slot check off)", args.overpass_url)

    stage_functions = {
        "network": stage_network,
        "districts": stage_districts,
        "elevation": stage_elevation,
        "barriers": stage_barriers,
        "pois": stage_pois,
        "buildings": stage_buildings,
        "sightlines": stage_sightlines,
        "landmarks": stage_landmarks,
    }
    args.computed_stages = set()
    for stage in STAGES:
        if stage not in args.run_stages:
            continue
        log.info("========== stage: %s ==========", stage)
        before = _checkpoint_times(stager, stage)
        stage_functions[stage](args, stager)
        # Only a stage that wrote new checkpoints makes the ones downstream stale; a stage that
        # skipped (checkpoints present) or had nothing to write (no DTM, no heights) does not.
        if _checkpoint_times(stager, stage) != before:
            args.computed_stages.add(stage)
            provenance.record_stage(stager.dir, stage, args, list(STAGE_CHECKPOINTS[stage]))
            _invalidate_downstream(args, stager, stage)

    finalize(args, stager)
    return 0


if __name__ == "__main__":
    sys.exit(main())
