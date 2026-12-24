# Data pipeline

Turns raw city inputs into the GeoPackages and CSVs the Java simulation reads. The scripts are divided
like the modules of the model:

| Folder | Builds | Read by |
|---|---|---|
| `00_city_preparation.py` | a city's base layers from OpenStreetMap, calling `core/` and `cityimage/` | every module |
| `core/` | the street network: junctions, streets, official buildings | every module |
| `cityimage/` | the elements of the image of the city: districts and barriers (landmarks and sight lines are computed by cityImage, in step 0) | `cityimage`, `empirical`, `learning` |
| `activity/` | census, employment, commuters, rail, car parks, accommodation, sights | `activity`, `night`, `learning` |
| `night/` | street lighting and how open each street is | `night` |

`learning`, `social` and `empirical` need no data of their own from here. What the folders share stays
at the top: `paths.py` (folder conventions), `provenance.py` (how a city was built), `dependencies.py`
(the cityImage and walkscape needed). Only the network is required: a city without one of the other
layers runs without the mechanism it feeds.

**Folders** (`pipeline/paths.py`): raw, user-supplied material lives in **`inputData/<City>/`**;
everything the simulation loads is written to **`src/main/resources/<City>/`**; intermediates (step
outputs consumed only by later steps, staging checkpoints, `prep_config.json`) stay in
`inputData/<City>/`, so the resources folder holds nothing but simulation inputs. Scripts look for an
input in `inputData/<City>/` first, then in the resources folder.

**Naming: every file is `<City>_…`**, where `<City>` is the folder name under both `inputData/` and
`src/main/resources/`, and `Pars.cityName`. Every script and launcher only asks for the city (`--city`).
With the wrong name the simulation silently falls back to its defaults (`mean_lux` to 0, for example).

## Running

Double-clickable launchers in `scripts/` (Windows), each **prompts for the city**:

| Launcher | Runs | Produces |
|---|---|---|
| `build_city.bat` | `pipeline/00_city_preparation.py` | `<City>_nodes/_edges/_nodesDual/_edgesDual/_barriers/_buildings/_POIs/_sight_lines2D.gpkg` |
| `build_city_remote.bat` | the same, **on the server** (via SSH) | the same, in the server checkout |
| `build_census.bat` | `pipeline/activity/01_census_istat.py` (Italian cities) | `<City>_censusData.gpkg` |
| `build_lighting.bat` | `pipeline/night/build_lighting.py` | the lit edges and the directional lookup |
| `build_transit_layer.bat` | `scripts/build_transit_layer.py` | snaps any GTFS feed's stops (folder or zip; `--gtfs` to name one; basic and extended `route_type`s) to the street nodes and counts each stop's departures on a weekday (`--date`, default the busiest Wednesday in the feed): `<City>_transit_stops.gpkg` / `.csv` |
| `run_night_comparison.bat` | `scripts/run_day_night_comparison.py` | runs the night module twice on one city and diffs the trip diagnostics |

Or from a terminal, in the repository's folder:

```bash
python pipeline/00_city_preparation.py --city Torino --place "Torino, Italy" --epsg 3003
python pipeline/activity/01_census_istat.py --city Torino
python pipeline/night/build_lighting.py --city Torino
```

The rules are tested with `python -m pytest pipeline/tests`, in the preparation environment plus `pytest`.

## City preparation (step 0)

`00_city_preparation.py` is one parameterised, **resumable** pipeline built on the
cityImage API (>= 3.3), with the pedestrian network from
[walkscape](https://github.com/g-filomena/walkscape). `scripts/build_city.bat` installs them when
the environment lacks them (cityImage from PyPI, walkscape from a checkout beside this repository,
otherwise from GitHub), and `python pipeline/dependencies.py` says whether it does. Stages — `network`, `districts`,
`elevation`, `barriers`, `pois`, `buildings`, `sightlines`, `landmarks` — are checkpointed under
`inputData/<City>/prep_staging/`; re-running resumes after the last completed stage
(`--force` recomputes; `--stages` selects a subset, e.g. `--stages sightlines,landmarks`).
A stage that writes new checkpoints removes those of the stages that read them (network ->
districts, elevation, barriers, sightlines, landmarks; buildings and elevation -> sightlines;
sightlines -> landmarks), and the shipped `<City>_sight_lines2D.gpkg`, with a warning naming the
stages to re-run - so `--stages network --force` can no longer ship the new edges with the previous
run's nodes. A stage that skips, or has nothing to write (no DTM, no heights), removes nothing.

The network stage cleans the downloaded network: dead ends stay, because laneways and cul-de-sacs are
walked, and nodes are not merged. The districts stage partitions the drive network's dual graph with
python-louvain, weighted by the **angular** change between segments (`rad`).

**Every city says how it was built: `src/main/resources/<City>/<City>_provenance.json`.**
`00_city_preparation.py` writes its `preparation` section: the command line, every setting, the
pedsimcity, cityImage and walkscape commits (and whether any had local changes), the package versions, the
inputs and the outputs with size, sha256 and feature count, and one record per stage - when it
computed its checkpoints and with what, or that this run reused them. A stage records itself in
`prep_staging/stage_provenance.json` when it computes, because a checkpoint reused by a later run
was made by an earlier one, possibly on another cityImage. `build_lighting.py` adds a `lighting`
section (steps run, the constants that shape the layer, inputs, outputs), and a raw input with a
`<file>.provenance.json` beside it - `os_mastermap_buildings.py` writes one - is carried in. A
GeoPackage stores its write time, so the same data written twice has two hashes: the sha256 names
the file, not the data. For layers built before this existed, `python pipeline/provenance.py
--city <City> --from-log <run log>` reads the stages back from the run's log.

**How the network is shaped is saved with the city.** `--network-clip-buffer`, `--sidewalk-policy`
(walkscape's: `sidewalks`, the default, drops a centreline whose sidewalks are drawn as walkways;
`centrelines` drops the sidewalks), `--min-building-area` (the smallest analysed footprint; smaller
buildings only occlude), `--junction-tolerance` and `--along-water-limit` (both below) are written to
`prep_config.json` like the place and EPSG, and a later run without them uses the saved values, so a
rebuild cannot fall back to a default that changes every node.

The shipped Torino, Melbourne and London carry both the sidewalks and the centrelines (cityImage
2.x's `keep_both`). A rebuild gives a network of sidewalks: a road stays only where its sidewalks are
not drawn, flagged `ped="noEvidence"` when no tag says people walk on it.

Two options for where the data comes from. `--districts-place '<OSM place>'` identifies the
districts on that place's drive network rather than the study area's, then assigns them to the
pedestrian nodes - regions are a property of the whole city, e.g. `'Greater London, UK'` for central
London; it is saved in `prep_config.json`. `--overpass-url <endpoint>` sends every OSM download to
another Overpass instance: from the University of Liverpool network only one of
`overpass-api.de`'s four addresses accepts connections, so downloads there fail or stall at random;
`https://maps.mail.ru/osm/tools/overpass/api` is reachable, if slow.

`scripts/build_city.bat` offers a **stage-group menu** — everything / base layers only
(network, districts, barriers, pois: fast, inspect in QGIS) / landmarks only (buildings,
sightlines, landmarks: heavy, run overnight) / custom list — and asks for the OSM place
and EPSG **only on the first run** for a city: they are saved to
`inputData/<City>/prep_config.json` and reused, so stage re-runs cannot mismatch them.

Optional raw inputs in `inputData/<City>/` (also found in the resources folder),
projected in the city CRS:

- `<City>_extent.gpkg` — a polygon for a study area that is not a named place. When present,
  every OSM download (network, barriers, POIs, buildings, historic features) is confined to it and
  the `place` in `prep_config.json` is only a label.
- `<City>_officialBuildings.gpkg` (legacy name `<City>_detailedBuildings.gpkg`, still
  read) — an **official** building dataset. When present its geometries become the
  **obstructions** (authoritative footprints, replacing the OSM ones), and its own
  `height`/`base` columns are used as-is. Land use / DMA are still borrowed from OSM by
  largest overlap (cityImage's land-use classifier is OSM-vocabulary-specific).
- `<City>_studyArea.gpkg` — an optional polygon delimiting the **analysed** buildings
  (those scored and shipped as `<City>_buildings.gpkg`). Their scores are still computed
  against the full obstructions, so boundary buildings keep a complete neighbourhood.
  Without it, `--analysis-radius <m>` keeps the buildings within that distance of the
  obstructions' union centroid; with neither, every obstruction is analysed.
- `<City>_buildingHeights.gpkg` — a dedicated **height** layer (polygons with a `height`
  field, `base` optional). Heights are joined onto the footprints by largest overlap
  (`assign_building_heights_from_other_gdf`). Use this to attach heights to OSM footprints
  without a full official dataset.
- `<City>_DTM.tif` (bare-earth **terrain**) — gives node `z` (elevation stage) and
  building `base` (ground under the footprint).
- `<City>_DEM.tif` / `<City>_DSM.tif` (first-return **surface**, rooftops included —
  "DEM" is accepted because surface models are often shipped under that generic name) —
  together with the DTM, derives above-ground building heights as surface − terrain
  (`ci.assign_elevations_from_rasters`) when no earlier source provided them. A DTM
  alone cannot give heights — only `z` and `base`.

**OS MasterMap (Great Britain).** `pipeline/core/os_mastermap_buildings.py --city <City> --order
<unzipped Digimap order>` turns a Digimap order of OS MasterMap Topography Layer (GeoPackage,
Buildings) and Building Height Attribute (CSV) into `<City>_officialBuildings.gpkg`. Heights join on
the OS TOID; `height` is RelHMax (roof top above ground). Where OS has no height and
`<City>_DSM.tif` (EA first-return composite) and `<City>_DTM.tif` cover the footprint, the height is
the surface's 90th percentile inside it minus the median terrain, recorded in `height_source`
(`os_bha` / `lidar_dsm`); on London that matches RelHMax to a median -1.0 m and lifts coverage from
77% to 97% of footprints. Archways, footbridges and bridges are left out: extruded from the ground,
they would block the view under them. `base` is left empty so the pipeline
samples it from `<City>_DTM.tif`, the same raster that gives the network nodes their `z`; a `base`
already present is used as is and the DTM is then ignored for buildings. `--base zero` writes 0 for a
city without a DTM, `--base absolute` writes AbsHMin. RelH2 and AbsHMin are kept as columns.

The height cascade is official layer's own height/base → `buildingHeights.gpkg` overlap →
DEM/DSM−DTM. **OSM `height`/`building:levels` tags are never used.** Without any height
source the sight-lines stage is skipped with a warning and the sim runs without
3D-visibility landmark navigation. Without a DTM, node `z` and building `base` stay at
ground 0 (flat city assumption — fine for Turin's centre, wrong for hilly cities).

Output filenames and columns follow the Java readers exactly: `_sight_lines2D`,
`_nodesDual`/`_edgesDual`, barrier kind in a `type` column, `district`/`gateway` ints on
nodes, `deg` on dual edges.

**Districts and barriers** are put on the network by the pipeline (`cityimage/districts.py`,
`cityimage/barriers.py`); cityImage gives the partition, the water, the railways and the main roads.
Districts are numbered by size and drawn as the Voronoi cells of their streets, which tile the hull of
the pedestrian nodes. Each park of 10 ha or more is a barrier of its own, and a street between two parks
is within neither (`w_parks`). Barriers are clipped to the network's envelope, but which streets lie
inside a park is read from the park's **whole** outline.

**Rivers.** cityImage gives the water's edge, so a river is its two banks and not the line in its
middle. Here the two banks are one barrier, from one confluence to the next: an agent that has reached
the river does not have to reach its other bank too. A lake or the sea keeps the barriers cityImage gives
it. A street is *along* the water (`a_rivers`) when it is the first one from it, on either
side, within `--along-water-limit` metres (default 100): not the streets behind it, nor a bridge. Where
the first one is a path, the first road behind it is along the water too: agents know the main roads, and
not every path.

**The class of a street.** A sidewalk drawn as a way of its own is a `footway` in OSM whatever it runs
beside. `streetClass` in `<City>_edges.gpkg` is the class of the street the edge belongs to, from
walkscape's `street_corridors`: for a sidewalk or a side road, the highest class among its street's roads
within 40 m, in the network or not. A crossing or a link keeps its own `highway`. The simulation tells
from it which streets everybody knows; `highway` is unchanged. A city without the column is read by
`highway`.

**Junctions.** A network that draws the sidewalks has several nodes at one junction. `junctionID` in
`<City>_nodes.gpkg` groups those joined by streets and all within `--junction-tolerance` metres of each
other (default 15; 0 takes each node as a junction). The network is not changed; three things go by
junction (`core/junctions.py`):

- betweenness (`Bc_Rd`) is computed on the network with one node per junction, and every node of a
  junction has its value;
- a building's `3dvis` counts a junction it is seen from once, by the longest sight line;
- in `<City>_sight_lines2D.gpkg` every node sees what any node of its junction sees. A line added this
  way has the node's `nodeID` and starts at the corner the building is seen from.

**Shipped cities.** They are those of cityImage 2.2.0 and are not rebuilt by this version: a rebuild
changes the network, and with it every `edgeID` and what is keyed on it. `CHANGELOG.md` says what each
version changed. GeoMason-light builds the graphs from the layers' end coordinates, not from `u`/`v`;
after a rebuild, `mvn test -Pslow-tests -Pall-modules -Dtest=GraphLayersContractTest` checks that every
city's layers build the graphs they describe.

`--stages barriers` also runs on a city whose staging folder has no network checkpoint: it integrates the
barriers into the shipped `<City>_edges.gpkg`, replaces that file's barrier columns (`a_rivers`,
`w_parks`, `p_barr`, `n_barr`) and keeps its `edgeID`s, so layers joined on them (lighting, sensor links)
stay valid. Nodes and the dual graph are left alone.

The buildings layer is `<City>_buildings.gpkg`: the **analysed** footprints, carrying
scalar `land_use` + `DMA` and the landmark scores `gScore_sc`/`lScore_sc` as optional
columns. The wider context set is written alongside as `<City>_obstructions.gpkg`. That
obstructions layer is also cached in `inputData/<City>/` the first time it is built and
**reused as-is** on later runs (skipping the OSM/official regeneration); delete it to
force a rebuild.
There is no separate landmarks file — landmarks are the runtime subset of buildings whose
scores pass the `RouteChoicePars` thresholds.

The `pois` stage writes `<City>_POIs.gpkg`: one point per OSM feature tagged with the
use vocabulary the activity module classifies (`amenity`, `shop`, `leisure`, `tourism`,
`sport`, `office`); `PoiClassifier` turns these (plus tagged buildings) into per-node
attraction weights for purpose-aware destination choice.

It needs the heavier `pedsimcity-prep` Conda environment (`environment-prep.yml`): igraph (centrality),
python-louvain (districts), dask (parallel 2D obstruction check). The sight-lines stage is the most
expensive one:

- it only considers pairs of observer and target within `--max-sightline-distance` metres (default
  **2000**; 0 considers all pairs, much slower): longer sight lines are few and mostly obstructed;
- buildings are vertical extrusions with flat roofs, so a sight line is blocked where its plan crosses a
  footprint and its height is at or below that roof: exact for such buildings, with no 3D meshes.

The stage logs per-step wall times and a progress bar. On a large dense city (e.g. Barcelona) expect it
to run for a few hours. It writes its chunks to a temporary subfolder of the working directory, removed
once they are merged or on error.

### Running the preparation on the server

`scripts/build_city_remote.bat` runs the *same* step-0 pipeline on the remote server instead of your
laptop — worth it for the sight-lines stage, which wants the server's cores and RAM. It reads
the SSH host / key / remote base directory from **`server.properties`** (the same file the Java
remote-run uses; copy `server.properties.example` and fill it in), then over SSH it clones the
checkout on first use (public repo, HTTPS — override the URL with a `server.repoUrl` key),
`git pull`s the latest, and runs the pipeline in the `pedsimcity-prep` conda environment
(created from `environment-prep.yml` on first use; cityImage and walkscape brought up to date on
every run, unless `PREP_SKIP_CITYIMAGE_UPGRADE=1`; on first use it
also accepts the Anaconda default-channel Terms of Service so `conda env create` can proceed —
packages still resolve from conda-forge). It prompts
for city / place / EPSG / stages just like `scripts/build_city.bat`. The two helper
scripts are `pipeline/remote_prep.ps1` (client side) and `pipeline/run_prep_remote.sh` (server side).

**The run is detached and survives disconnection.** The pipeline is started under `setsid` with its
output redirected to a per-city log, so it is decoupled from the SSH connection: **hibernating the
laptop or dropping the link does not kill it** — the run keeps going on the server. The launcher
follows the log live; if you get disconnected, just **re-run `scripts/build_city_remote.bat` for the same
city and it reconnects** to the still-running job (detected by its recorded PID) and resumes
following. When the run finishes, the launcher reads its recorded exit code and — on success —
offers the download step. This matters most for the sight-lines stage, which runs for hours and,
if killed mid-way, restarts from scratch (earlier stages are checkpointed and skipped, but the
sight-lines stage itself has no sub-checkpoint).

Because the pipeline writes into the server checkout's `src/main/resources/<City>/`, the
outputs are immediately usable by the Java simulation running on that same server — no transfer
back. If instead you want them locally (to run the sim on your laptop or inspect the layers in
QGIS), the launcher offers a final step that `scp`s the produced `src/main/resources/<City>/`
back into your local checkout; say no to it when the sim runs on the server. Two prerequisites:

- **The server pulls from git**, so any code change (this launcher included) must be committed
  and pushed before the remote run can pick it up.
- **Inputs are uploaded automatically, curated and incrementally.** Before running, the launcher
  `scp`s only the files the pipeline reads — the `*_DTM/_DEM/_DSM` rasters, the
  `officialBuildings` / `detailedBuildings` / `buildingHeights` / `studyArea` `.gpkg` layers, the
  reused `_obstructions.gpkg` cache, and `prep_config.json` — skipping QGIS projects, PDFs, raw
  source layers and `prep_staging/` checkpoints. Files already on the server with a matching size
  are skipped, so re-runs send only what changed. It lists what it will upload and asks first; an
  OSM-only city (no such files) skips the step. Because inputs travel over scp, not git, the
  server needs no `git-lfs`. (Uploading `_obstructions.gpkg` makes the server *reuse* obstructions
  instead of rebuilding them — delete that file locally or on the server to force a fresh build.)

### Scripts to run by hand

| Script | Effect |
|---|---|
| `core/street_corridors.py` | writes `<City>_streets.csv`: for every `edgeID`, the street it belongs to (`street_id`, `street_name`, `street_role`), from walkscape's `street_corridors` - a corso with its controviali and sidewalks, or a pedestrian street with its arcades, is one street. Reads the network and never rewrites it; re-run after a network rebuild. Not read by the simulation; for per-street volumes and lighting |
| `core/os_mastermap_buildings.py` | official buildings with heights, Great Britain (above) |
| `core/remap_track_nodes.py` | `--city <City> --tracks <file>` points a track layer's origin and destination node IDs (London's GPS tracks, which are not in this repository) at a rebuilt network: each end takes the node nearest the first track point within 25 m, walking in from that end, so a track entering from outside the network takes the node it enters by. The previous IDs are kept as `<column>_old`, with `_snap_m` and `_outside_m` beside them |
| `cityimage/vista_walk_lengths.py` | the walked lengths of Melbourne's OD matrix, from the VISTA travel survey |

## Activity: people and places

All optional. Each is an adapter for one source that writes a country-neutral file, so another country
needs another adapter and no change in Java.

| Script | Effect |
|---|---|
| `01_census_istat.py` | **Italy**: reads `<City>_censusData_raw.gpkg` (census sections with the `P*` variables) and writes `<City>_censusData.gpkg` with `residence_pct`, `residents`, `female_pct` (+ `retiree_pct`, `student_pct`, `worker_pct` when the age bands and the employment count are there). `female_pct` is `P3` less the female share of `P14–16`/`P30–32`: women of 15 and over, over the zone's adults, the base the persona shares use |
| `01_census_ons.py` | **England and Wales**: the same file from the 2021 census by LSOA (tables TS008 and TS007A) and the ONS boundaries, both downloaded. `--authorities "Liverpool,Sefton"` takes the zones of those local authorities; without it, the zones that hold a node of the network. `female_pct` is over all residents, and there is no `worker_pct` |
| `employment_istat.py` | **Italy**: downloads the 2011 industry-census employees per census section (`dati-sce_2011.zip`) and the 2011 section polygons into `inputData/<City>/istat_employment_2011/`, writes `<City>_employment.gpkg` (`zoneID`, `employees`, and by firms / public / non-profit) in the network's CRS. When present it is the WORK attraction. `python pipeline/activity/employment_istat.py --city Torino --procom 1272` |
| `employment_bres.py` | **England and Wales**: the same file from the Business Register and Employment Survey, employees by 2011 MSOA (Nomis, `--year`, default 2023). Coarser than the ISTAT sections: an MSOA holds some 7,000 residents. `--authorities` as above |
| `inbound_commuters_istat.py` | **Italy**: the 2011 commuting matrix (`matrici_pendolarismo_2011.zip`, into `inputData/<City>/istat_pendolarismo_2011/`) → `<City>_inbound_commuters.csv`, everyone who lives elsewhere and works or studies in the city. Generic schema, which any national adapter must write: `origin_id`, `origin_x`/`origin_y` (centroid in the network CRS), `motive` (`work`/`study`), `mode` (`train`, `tram`, `metro`, `bus`, `coach`, `works_bus`, `car_driver`, `car_passenger`, `motorbike`, `bicycle`, `walk`, `other`), `leave_from_min`/`leave_to_min`, `journey_from_min`/`journey_to_min`, `female`, `people`. ISTAT's open-ended bands become minutes here (before 7:15 from 6:00, after 9:14 to 10:30, over an hour to 90 min). `python pipeline/activity/inbound_commuters_istat.py --city Torino --procom 1272` |
| `rail_reach.py` | **generic**: one or more rail GTFS feeds (`--gtfs`, default `inputData/<City>/rail_gtfs/*.zip`; `route_type` 2 or 100-199) → `<City>_rail_stations.csv` (the feeds' stations inside the network, merged within 300 m and snapped) and `<City>_rail_reach.csv` (for each origin of `--origins`, default the inbound commuters, the city stations its trains call at, and how many trains). A train commuter alights at the reachable station nearest its workplace. Torino: Regione Piemonte regional trains (CC-BY 2.5) + SFM 2014-2016 (the last open SFM feed); pass `--source` for each feed so the provenance says where it came from |
| `parking.py` | **generic**: parking structures (`--parking`, a CSV with `lat`/`lon` or any vector file, capacity in `--capacity-column`; OpenStreetMap multi-storey and underground car parks with a `capacity` tag when omitted) and the zone where a car is left in one (`--zone`, any polygon layer, `zip://` included) → `<City>_parking.csv` and `<City>_restricted_zone_nodes.csv`. A car driven into the zone is parked within the structures' capacity and the rest walked; elsewhere it is left at the door |
| `parking_5t_torino.py` | **Turin**, for `parking.py`: downloads 5T's parking structures (`get_pk`, CC-BY) as `inputData/Torino/parking/parking.csv` and the Comune's ZTL perimeters (`ztl_geo.zip`); then run `parking.py --parking ... --zone zip://...` |
| `accommodation.py` | **generic**: tourist accommodation (`--accommodation`, a CSV with `lat`/`lon` and `beds`, or any vector file; OpenStreetMap `tourism` = hotel, hostel, guest_house, motel, apartment when omitted, beds from the `beds` tag, twice `rooms`, else `--default-beds`) → `<City>_accommodation.csv`, beds per establishment snapped to a node. The night's tourists sleep there in proportion to the beds |
| `accommodation_torino.py` | **Turin**, for `accommodation.py`: the Regione Piemonte register of accommodation (six tables, Comune di Torino open data, CC-BY, 2020), cached in `inputData/Torino/accommodation/register/`, → `inputData/Torino/accommodation/accommodation.csv`. A third of the beds have no coordinates; each type's located establishments are scaled up to the type's total. No short-term lets |
| `sights.py` | **generic**: the POIs whose `tourism` tag is a sight (attraction, museum, gallery, viewpoint, zoo, theme_park) plus `--visitors` (a CSV of counted sites: `name`, `lat`, `lon`, `visitors`, each replacing the POIs within `--merge-metres`) → `<City>_sights.csv`, yearly visitors per sight, the SIGHTSEEING attraction. An uncounted sight weighs `--default-visitors` (10,000, unsourced). Torino: the nine most visited museums in the city, Osservatorio Culturale del Piemonte 2023, in `inputData/Torino/sights/visitors.csv` |

The census is population structure only: what attracts people comes from the points of interest, the
tagged buildings and the employment layer. The raw census is left untouched, so re-running is safe.

## Night: lighting and openness

`night/build_lighting.py` runs the steps in order, stops at the first failure, and skips a step whose
output exists unless `--force` is given. Step 2 has two **adapters**, chosen by the lamp inventory the
city provides; both write the same intermediate, so steps 3 and 4 are shared.

| Step | Script | Effect |
|---|---|---|
| 2 (Turin schema) | `02_street_lights_torino.py` | reads `<City>_puntiLuce.gpkg` (Italian open-data `puntiLuce` schema: `potenza_w_max`, `altezza_palo_m`, `tecnologia`, `uso_ottica`, …) and derives real per-lamp physics, filling missing power by technology median and missing mounting height by support type (see below) |
| 2 (generic) | `02_street_lights_generic.py` | reads lamp points, `<City>_streetlights.gpkg`, and applies assumed physics (power 100 W, height 9 m, efficacy 70 lm/W, DLOR 0.80), except the `power_w` and `height_m` an inventory gives lamp by lamp (`power_w_assumed`, `height_m_assumed` for values its author assumed). Lamps further than 500 m from the network's bounding box are left out |
| 3 | `03_street_lights.py` | → `<City>_edges_illuminated_continuous.gpkg` (`mean_lux`, to resources) + `<City>_nodes_2m_densified_illuminated.gpkg` (intermediate, to `inputData/`) |
| 4 | `04_directional_lighting.py` | → `<City>_directional_lighting_lookup.csv` (to resources) |

`night/street_isovists.py` is run by hand: it writes `<City>_street_isovists.csv`, how open each street is
(smallest and mean isovist area) and how many corners along it hide what is beyond, from walkscape's
`street_isovists` over the building footprints, plus a GeoPackage and two maps for inspection. Read by the
night module's enclosure cost; keyed by `edgeID`, so re-run it after a network rebuild:
`python pipeline/night/street_isovists.py Torino --workers 8`.

The raw lamp file is read from `inputData/<City>/`; the step-2 intermediate is written back there. Only
the outputs of steps 3 and 4 the simulation reads land in the resources.

**Comparing two photometric assumptions** takes `--falloff-law` and `--variant` on steps 2 and 3.
A `--variant` suffixes every file the pair writes and diverts the edges layer to `inputData/`, so a
comparison can never overwrite the layer the simulation reads. Both steps need the same law, since
step 2 applies the normalisation and step 3 the propagation:

```bash
python pipeline/night/02_street_lights_torino.py --city Torino --falloff-law lambertian --variant lambertian
python pipeline/night/03_street_lights.py        --city Torino --falloff-law lambertian --variant lambertian
```

`--no-pole-height` on step 2 does the same job for the one mounting-height constant that has no
source. Each step prints the `pct_unlit` and `mean_lux` distribution beside the physics that
produced it, which is what the comparison is read off.

**Running the lighting steps on the server** has no launcher of its own; the steps are invoked
directly in the same `pedsimcity-prep` environment, and three things bite:

```bash
export PATH=/mnt/home/gabriele/miniconda3/bin:$PATH        # .bashrc returns early for ssh <command>
export PROJ_DATA=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/share/proj
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
cd /mnt/home/gabriele/PedSimCity
nohup $PY pipeline/night/02_street_lights_torino.py --city Torino > ~/runs/Pipeline/<YYYY-MM-DD>_torino-lighting/logs/step2.log 2>&1
```

- **`PROJ_DATA` is not set by the env**, and without it GDAL prints
  `PROJ: proj_create_from_database: Open of .../share/proj failed` before every read.
- **The steps write into the server checkout**, so a run there and a run on the laptop produce two
  layers of the same name; `scp` the winner back rather than leaving both.
- **Never `pgrep -f` on a pattern that also matches your own ssh command line.** `pgrep -f
  04_directional` matches the `bash -c` wrapper running it, so a poll loop written that way reports
  the step as still running forever. Match the full invocation, or check the log.

### Lamps and occlusion

- **A building does not occlude the lamp mounted on it.** A wall bracket or an arcade fixture whose point
  falls up to `ARCADE_DEPTH_M` (5 m) inside a footprint lights the street in front of it, while a lamp
  deeper inside the block stays occluded. On Torino that is 5,092 of the 5,873 lamps inside a footprint.
  A sight line grazing a corner is not blocked (`crosses()`, not `intersects()`).
- **Mounting height is imputed from the support.** `altezza_palo_m` is missing for 45% of the Turin
  inventory, nearly all of it on supports with no pole. A support type with some measured heights supplies
  its own median; one with **none** has no pole to measure and takes `NO_POLE_HEIGHT_M` (4 m).
- **Every lamp says where its height comes from**, in `altezza_source` (`measured`, `support_median`,
  `no_pole_assumed`, `global_median`, `default`, `assumed`); steps 2 and 3 print the counts, and step 3
  stops on a missing height.
- **`04_directional_lighting.py` reads 15 m ahead**, the observation distance recommended by Fotios, Yang
  & Uttley (2015).

### The falloff law: `"isotropic"`

`lighting.py` pairs the normalisation of the flux with its propagation, and steps 2 and 3 print
`describe_law()` beside their numbers:

| `FALLOFF_LAW` | normalisation | propagation | summation radius, Torino inventory |
|---|---|---|---|
| `"mixed"` | `F / pi` | `E = I h / D^3` | 112.5 m |
| `"lambertian"` | `F / pi` | `E = I0 h^2 / D^4` | 67.7 m |
| `"isotropic"` **(in force)** | `F / (2 pi)` | `E = I h / D^3` | 88.7 m |

All three were run over the same 44,278 Torino edges, same lamps, same buildings:

| law | `pct_unlit` mean / median | fully unlit | fully lit | `mean_lux` | edges under 5 lux |
|---|---|---|---|---|---|
| mixed | 11.1 / 0.0 | 7.1% | 81.6% | 25.57 | 9.4% |
| isotropic | 24.3 / 0.0 | 11.4% | 56.3% | 12.72 | 18.5% |
| lambertian | 29.3 / 12.1 | 13.1% | 44.5% | 14.80 | 20.5% |

Two things the table says that an argument would not have.

- **`isotropic` is `mixed` with the consistent divisor and nothing else.** Same propagation, so the same
  spatial pattern; `mean_lux` exactly halved. The difference between them is a *level*, not a shape
  - and the level is not the falloff law's to set.
- **`lambertian` is a different shape, and the wrong one here.** It has the higher `mean_lux` of the
  two consistent laws and still the worse `pct_unlit`, because `cos(theta)` piles light under the
  pole and takes it from the mid-span between two poles. That mid-span is what `min_lux` and
  `pct_unlit` exist to measure, and a cobra-head's whole design is lateral throw, so Lambertian is
  backwards for this inventory.

`"mixed"` was also doing something the night module cannot want: under it **81.6% of Turin's streets
contain no unlit sample point at all**, which very nearly deletes the module's subject.

**None of the three is correct.** A per-luminaire IES/LDT photometric file is what would settle it,
and the same file would settle DLOR below; both wait on the same thing.

### DLOR replaced the utilisation factor, 16 September 2026
### The downward light output ratio (DLOR)

The middle factor in `I_down = lamp_lumens * X / normalisation` is the share of **lamp** lumens the
**luminaire** emits downward, a quantity EN 13032-1 defines by measuring the luminaire under standardised
conditions. It is not a utilisation factor, the share of flux landing on the carriageway: that depends on
height, road width and overhang, which the propagation law already accounts for.

Two facts bound DLOR for Turin:

- **Upward flux is regulated to nothing.** Regione Piemonte L.R. 31/2000 Allegato A punto 1(a), as
  amended by L.R. 3/2018, caps intensity at 0-0.49 cd per 1000 lm for gamma >= 90 degrees. ULOR is
  therefore ~0 for any compliant installation, and DLOR ~ LOR.
- **A LED luminaire's photometry is the luminaire's.** Its rated efficacy is already a luminaire
  efficacy (the map gives LED 120 lm/W), so LOR is 1.0 by convention. A discharge lamp's 90 lm/W is
  the bare lamp's, and the optic around it is what costs.

| technology | optic | DLOR | Torino |
|---|---|---|---|
| LED | road | 1.00 | 59,742 (59.9%) |
| LED | decorative lantern | 0.85 | 117 (0.1%) |
| discharge / undetermined | road | 0.80 | 31,058 (31.1%) |
| discharge / undetermined | decorative lantern | 0.55 | 8,825 (8.8%) |

Mean 0.898. **The four values are engineering judgement**, and step 2 says so.

On Torino the canonical layer has a `mean_lux` of 24.84, `pct_unlit` 11.35 on average, 80.4% of the edges
fully lit and 9.6% under 5 lux (`darkSpotLuxThreshold`).

### How much rests on `NO_POLE_HEIGHT_M`

It has no source, so what there is instead is a bound: the lighting of Torino computed at three values of
the height given to the 38.2% of Turin's lamps
whose support type has no measured height anywhere:

| no-pole height | `pct_unlit` mean | fully lit | `mean_lux` | edges under 5 lux | `min_lux` mean |
|---|---|---|---|---|---|
| 3.0 m | 11.93 | 79.2% | 25.40 | 9.8% | 14.97 |
| **4.0 m (in force)** | **11.35** | **80.4%** | **24.84** | **9.6%** | **15.66** |
| 6.0 m | 10.79 | 81.9% | 23.85 | 9.3% | 16.35 |

**Doubling the height of 38% of the inventory moves the share of edges below the service level by
half a percentage point.** The reason is in the law rather than in the data: a higher lamp has a
lower peak directly beneath it (`E = I/h^2` at `d = 0`) and a wider spread, so `mean_lux` falls while
`min_lux` rises and the two effects on "is this point lit" very nearly cancel on a dense urban
network where several lamps are in range of every point. The constant is worth a source; it is not
worth blocking a run for.

### Still open

1. **The arcade depth is a judgement, not a measurement.** 5 m is where Turin's portico depth and the
   observed distribution meet (median 1.6 m inside, 87% within 5 m, 316 lamps deeper than 10 m). A
   different city needs a different number.
2. **`NO_POLE_HEIGHT_M` wants a source.** EN 13201 and UNI 11248 prescribe no mounting height; CEI 64-8/7
   section 714 gives a floor (a luminaire whose lamp is reachable without a tool must be above 2.8 m);
   Regione Piemonte L.R. 31/2000 Allegato A punto 1(d) constrains the spacing-to-height *ratio* (> 3.7).
   The one source that may settle it and has not been read is Turin's own PRIC, whose "fascicolo completo
   apparecchi" is on `comune.torino.it`. `DEFAULT_HEIGHT_M` (9.0) is the last rung and should reach nothing
   on a real inventory: if `altezza_source` reports `default`, that city's step-2 output is the thing to fix.
3. **The four DLOR values and the falloff law** both wait on the same thing, a per-luminaire IES/LDT
   photometric file.

A full Torino run of step 3 takes about 10 minutes.
