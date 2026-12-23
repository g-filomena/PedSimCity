# Data pipeline

Turns raw city inputs into the GeoPackages / CSVs the Java simulation reads.

**Folders** (shared conventions in `pipeline/paths.py`): raw, user-supplied material
lives in **`inputData/<City>/`**; everything the simulation loads is written to
**`src/main/resources/<City>/`**; intermediates (step outputs consumed only by later
steps, staging checkpoints, `prep_config.json`) stay in `inputData/<City>/`, so the
resources folder holds nothing but simulation inputs. Scripts resolve inputs by
searching `inputData/<City>/` first, then the resources folder.

**Naming: every file is `<City>_…`**, where `<City>` = the folder name under both
`inputData/` and `src/main/resources/` = `Pars.cityName`. Every script and launcher
only ever asks for the city (`--city`).

## Running

Double-clickable launchers at the repo root (Windows), each **prompts for the city**:

| Launcher | Runs | Produces |
|---|---|---|
| `scripts/build_city.bat` | `pipeline/00_city_preparation.py` | the base simulation layers from OSM: `<City>_nodes/_edges/_nodesDual/_edgesDual/_barriers/_buildings/_POIs/_sight_lines2D.gpkg` |
| `scripts/build_city_remote.bat` | the same, **on the server** (via SSH) | same outputs, written into the server checkout's `src/main/resources/<City>/` |
| `scripts/build_census.bat` | `pipeline/01_census_istat.py` | **ISTAT (Italian cities) only**: reads raw `<City>_censusData_raw.gpkg` and writes enriched `<City>_censusData.gpkg` |
| `scripts/build_lighting.bat` | `pipeline/build_lighting.py` | lighting from the lamp inventory (rich attributes or bare points) |
| `scripts/build_transit_layer.bat` | `scripts/build_transit_layer.py` | snaps any GTFS feed's stops (folder or zip; `--gtfs` to name one; basic and extended `route_type`s) to the city's street nodes and counts each stop's departures on a weekday (`--date`, default the busiest Wednesday in the feed) → `<City>_transit_stops.gpkg` / `.csv`; read by the activity tier's public-transport legs |
| `scripts/run_night_comparison.bat` | `scripts/run_day_night_comparison.py` | runs the night module twice on one city and diffs the trip diagnostics |

Or from a terminal:

```bash
python pipeline/00_city_preparation.py --city Torino --place "Torino, Italy" --epsg 3003
python pipeline/01_census_istat.py     --city Torino
python pipeline/build_lighting.py      --city Torino
```

**Comparing two photometric assumptions** takes `--falloff-law` and `--variant` on steps 2 and 3.
A `--variant` suffixes every file the pair writes and diverts the edges layer to `inputData/`, so a
comparison can never overwrite the layer the simulation reads. Both steps need the same law, since
step 2 applies the normalisation and step 3 the propagation:

```bash
python pipeline/02_street_lights_torino.py --city Torino --falloff-law lambertian --variant lambertian
python pipeline/03_street_lights.py        --city Torino --falloff-law lambertian --variant lambertian
```

`--no-pole-height` on step 2 does the same job for the one mounting-height constant that has no
source. Each step prints the `pct_unlit` and `mean_lux` distribution beside the physics that
produced it, which is what the comparison is read off.

## City preparation (step 0)

`00_city_preparation.py` is one parameterised, **resumable** pipeline built on the
cityImage API (>= 3.3), with the pedestrian network from
[walkspace](https://github.com/g-filomena/walkspace). `scripts/build_city.bat` installs them when
the environment lacks them (cityImage from PyPI, walkspace from a checkout beside this repository,
otherwise from GitHub), and `python pipeline/dependencies.py` says whether it does. Stages — `network`, `districts`,
`elevation`, `barriers`, `pois`, `buildings`, `sightlines`, `landmarks` — are checkpointed under
`inputData/<City>/prep_staging/`; re-running resumes after the last completed stage
(`--force` recomputes; `--stages` selects a subset, e.g. `--stages sightlines,landmarks`).
A stage that writes new checkpoints removes those of the stages that read them (network ->
districts, elevation, barriers, sightlines, landmarks; buildings and elevation -> sightlines;
sightlines -> landmarks), and the shipped `<City>_sight_lines2D.gpkg`, with a warning naming the
stages to re-run - so `--stages network --force` can no longer ship the new edges with the previous
run's nodes. A stage that skips, or has nothing to write (no DTM, no heights), removes nothing.

The network stage cleans the downloaded network, consolidates junctions within
`--consolidate-tolerance`, and **cleans again**: consolidation leaves pseudo-nodes, dead ends and
near-copies of a street (a street and its sidewalk merged at both ends). The districts stage
partitions the drive network's dual graph with python-louvain weighted by the **angular** change
between segments (`rad`); until cityImage 2.2.0 that weight was missing from the dual graph and every
partition was topological.

**Every city says how it was built: `src/main/resources/<City>/<City>_provenance.json`.**
`00_city_preparation.py` writes its `preparation` section: the command line, every setting, the
pedsimcity, cityImage and walkspace commits (and whether any had local changes), the package versions, the
inputs and the outputs with size, sha256 and feature count, and one record per stage - when it
computed its checkpoints and with what, or that this run reused them. A stage records itself in
`prep_staging/stage_provenance.json` when it computes, because a checkpoint reused by a later run
was made by an earlier one, possibly on another cityImage. `build_lighting.py` adds a `lighting`
section (steps run, the constants that shape the layer, inputs, outputs), and a raw input with a
`<file>.provenance.json` beside it - `os_mastermap_buildings.py` writes one - is carried in. A
GeoPackage stores its write time, so the same data written twice has two hashes: the sha256 names
the file, not the data. For layers built before this existed, `python pipeline/provenance.py
--city <City> --from-log <run log>` reads the stages back from the run's log.

**How the network is shaped is saved with the city.** `--consolidate-network`,
`--consolidate-tolerance`, `--remove-dead-ends`, `--network-clip-buffer`, `--sidewalk-policy`
(walkspace's: `sidewalks`, the default, drops a centreline whose sidewalks are drawn
as walkways; `centrelines` drops the sidewalks) and `--min-building-area` (the smallest analysed footprint; smaller
buildings only occlude) are
written to `prep_config.json` like the place and EPSG, and a later run without them uses the saved values, so
a rebuild cannot fall back to a default that changes every node. Torino and Melbourne are built
without consolidation (Melbourne clipped 100 m inside its boundary): at 15 m it folds the
separately mapped sidewalks into the roads, and on Torino it halves the network (30,900 -> 13,526
nodes). The launchers pass these only when answered, so a blank answer keeps the saved choice.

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

**OS MasterMap (Great Britain).** `pipeline/os_mastermap_buildings.py --city <City> --order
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

**What a rebuild produces depends on the cityImage version.** From 3.3.0:

- the pedestrian network is walkspace's: ways are cut at junctions and the sidewalk rules judge
  every road before the pedestrian filter;
- districts are numbered by size and do not depend on the order of the streets, and are drawn as the
  Voronoi cells of their streets (`district_polygons`), which tile the hull of the pedestrian nodes;
- the facade area (`fac`) is measured on the side facing the nearest street, and `3dvis` is 0 only
  for a building no sight line reaches;
- a term of a landmark score that is unknown is skipped instead of counting 0;
- each park is a barrier of its own, however near the next one, and a street between two parks is
  within neither (`w_parks`);
- a street merged from several ways keeps all their names, joined by `"; "`; `lit` is the value
  covering most of its length;
- a building with no terrain cell under its footprint takes its `base` from the ground around it.

The pipeline, not cityImage, puts districts and gateways on the nodes (`pipeline/districts.py`) and
barriers on the streets (`pipeline/barriers.py`). A node the DTM has no value for keeps an empty `z` and
is not an observer of the sight lines.

From 2.2.0 (2.1.2 was never released):

- the network keeps `service=alley` laneways, and topology is fixed before islands are removed, so
  streets joined only at an unnoded crossing are no longer dropped;
- different streets between the same pair of junctions (a crescent, a loop round a block) are kept
  as parallel edges, and no node is ever added; a street mapped more than once becomes its middle
  copy (the centre line of the two middle ones when there is an even number). The old rule kept the
  longest and dropped the rest: 11.3 km of 207 km of Melbourne CBD streets;
- node consolidation keeps one of two edges it turns into the same line, and recomputes `length`;
- districts are seeded (`random_state=0`), so a rebuild reproduces them, and angular (above);
- park barriers sit on the park's edge rather than 10 m outside it, so streets along a park are no
  longer flagged as inside it, and roads and railways tagged `tunnel=no` stay barriers;
- heights are read one way (`known_heights`), a missing building `base` is 0, and sight-line
  targets start at the pipeline's 3 m (it passes `min_target_height`).

GeoMason-light builds the graphs from the layers' end coordinates, not from `u`/`v`; after a
rebuild, `mvn test -Pslow-tests -Pall-modules -Dtest=GraphLayersContractTest` checks that every
city's layers build the graphs they describe.

A network built on an earlier version differs in all of this, and its `edgeID`s differ from a new
build's.

The `barriers` stage clips barriers to the network's envelope, but tests which streets lie inside a
park (`w_parks`) against the park's **whole** outline: a ring the clip cuts open polygonises to
nothing, which used to leave every street inside a park on the envelope unflagged.

`--stages barriers` also runs on a city whose staging folder has no network checkpoint: it
integrates the barriers into the shipped `<City>_edges.gpkg`, replaces that file's barrier columns
(`a_rivers`, `w_parks`, `p_barr`, `n_barr`, `sep_barr`) and keeps its `edgeID`s, so layers joined on
them (lighting, sensor links) stay valid. Nodes and the dual graph are left alone.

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

It needs the heavier `pedsimcity-prep` Conda environment (`environment-prep.yml`):
igraph (centrality), python-louvain (districts), dask (parallel 2D obstruction check).
The sight-lines stage is the most expensive one, but two changes keep it tractable:

- **Distance cap.** It only considers observer→target pairs within
  `--max-sightline-distance` metres (default **2000**); longer sight lines are dominated
  by rare, mostly-obstructed lines that accounted for the bulk of the old runtime, so the
  cap gives a large speed-up with negligible effect on the visibility scores. Pass
  `--max-sightline-distance 0` to disable the cap and consider all pairs (much slower).
- **Closed-form 3D visibility.** Because buildings are vertical extrusions (flat roofs),
  occlusion is computed analytically — a sight line is blocked when its plan projection
  crosses a footprint and its height dips to/below that roof — instead of ray-tracing
  triangulated meshes. This is exact for such buildings and much faster, and it means the
  stage no longer needs `pyvista`/VTK.

The stage logs per-step wall times and a progress bar as it runs, one line each time the bar
advances. On a large dense city (e.g. Barcelona) expect it to run for a few hours; it is
checkpointed, so it resumes. cityImage's `compute_3d_sight_lines` writes its per-chunk
GeoPackages to a temporary subfolder of the working directory and removes it once they are
merged, or on error.

### Running the preparation on the server

`scripts/build_city_remote.bat` runs the *same* step-0 pipeline on the remote server instead of your
laptop — worth it for the sight-lines stage, which wants the server's cores and RAM. It reads
the SSH host / key / remote base directory from **`server.properties`** (the same file the Java
remote-run uses; copy `server.properties.example` and fill it in), then over SSH it clones the
checkout on first use (public repo, HTTPS — override the URL with a `server.repoUrl` key),
`git pull`s the latest, and runs the pipeline in the `pedsimcity-prep` conda environment
(created from `environment-prep.yml` on first use; cityImage and walkspace brought up to date on
every run, unless `PREP_SKIP_CITYIMAGE_UPGRADE=1`; on first use it
also accepts the Anaconda default-channel Terms of Service so `conda env create` can proceed —
packages still resolve from conda-forge). It prompts
for city / place / EPSG / stages / consolidation just like `scripts/build_city.bat`. The two helper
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

The `build_lighting*` scripts are thin **orchestrators**: they run the step scripts in
order, stop on the first failure, and skip a step whose output already exists unless
`--force` is given.

**Running the lighting steps on the server** has no launcher of its own; the steps are invoked
directly in the same `pedsimcity-prep` environment, and three things bite:

```bash
export PATH=/mnt/home/gabriele/miniconda3/bin:$PATH        # .bashrc returns early for ssh <command>
export PROJ_DATA=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/share/proj
PY=/mnt/home/gabriele/miniconda3/envs/pedsimcity-prep/bin/python
cd /mnt/home/gabriele/PedSimCity/pipeline
nohup $PY 02_street_lights_torino.py --city Torino > ~/runs/Pipeline/<YYYY-MM-DD>_torino-lighting/logs/step2.log 2>&1
```

- **`PROJ_DATA` is not set by the env**, and without it GDAL prints
  `PROJ: proj_create_from_database: Open of .../share/proj failed` before every read.
- **The steps write into the server checkout**, so a run there and a run on the laptop produce two
  layers of the same name; `scp` the winner back rather than leaving both.
- **Never `pgrep -f` on a pattern that also matches your own ssh command line.** `pgrep -f
  04_directional` matches the `bash -c` wrapper running it, so a poll loop written that way reports
  the step as still running forever. Match the full invocation, or check the log.

## Census (ISTAT — Italian cities only)

| Script | Effect |
|---|---|
| `01_census_istat.py` | **ISTAT adapter**: reads raw `<City>_censusData_raw.gpkg` (Italian census sections with the `P*` variables), writes enriched `<City>_censusData.gpkg` with `residence_pct`, `residents`, `female_pct` (+ `retiree_pct`/`student_pct` when the P14–P29 age bands are present, conditioning the persona mix per zone) — population structure only; destination attraction comes from `<City>_POIs.gpkg` / the buildings tags |

The census is population structure only (`P1` population; `female_pct` is `P3` less the female
share of `P14–16`/`P30–32` — women aged 15+, over the zone's adults, the same 15+ base the
persona shares use). The **output schema is the country-neutral contract** the Java side reads —
supporting another country (e.g. the UK from ONS output areas) means writing a sibling
adapter (`01_census_uk.py`) that emits the same columns from that country's raw census;
the Java side needs no change.

The script runs standalone (no orchestrator): `scripts/build_census.bat` calls it directly. The
raw census `<City>_censusData_raw.gpkg` is left untouched, so re-running is safe.

## Street lighting

One pipeline (`build_lighting.py`); step 2 has two **adapters** and the orchestrator
picks the right one from the lamp inventory the city provides. Both adapters write the
same intermediate (`<City>_streetlights_with_radius.gpkg`), so steps 3–4 are shared and
adapter-agnostic.

| Step | Script | Effect |
|---|---|---|
| 2 (Turin schema) | `02_street_lights_torino.py` | reads `<City>_puntiLuce.gpkg` (Italian open-data `puntiLuce` schema: `potenza_w_max`, `altezza_palo_m`, `tecnologia`, `uso_ottica`, …) and derives real per-lamp physics, filling missing power by technology median and missing mounting height by support type (see below) |
| 2 (generic) | `02_street_lights_generic.py` | reads a **point-only** lamp file `<City>_streetlights.gpkg` (no technical attributes) and applies uniform assumed physics (power 100 W, height 9 m, efficacy 70 lm/W, DLOR 0.80) |
| 3 | `03_street_lights.py` | → `<City>_edges_illuminated_continuous.gpkg` (`mean_lux`, to resources) + `<City>_nodes_2m_densified_illuminated.gpkg` (intermediate, to `inputData/`) |
| 4 | `04_directional_lighting.py` | → `<City>_directional_lighting_lookup.csv` (to resources) |

The raw lamp file is read from `inputData/<City>/`; the step-2 intermediate is written
back there. Only the step-3/4 outputs the sim reads land in resources. The generic
defaults live as constants at the top of `02_street_lights_generic.py`.

## Utilities

`remap_track_nodes.py --city <City> --tracks <layer>` points a track layer's origin and destination
node IDs (London's GPS tracks) at a rebuilt network: each end takes the node nearest the first
track point within 25 m, walking in from that end, so a track entering from outside the network
takes the node it enters by. The previous IDs are kept as `<column>_old`, with `_snap_m` and
`_outside_m` beside them.

| Script | Effect |
|---|---|
| `employment_istat.py` | **ISTAT adapter**: downloads the 2011 industry-census employees per census section (`dati-sce_2011.zip`) and the 2011 section polygons into `inputData/<City>/istat_employment_2011/`, writes `<City>_employment.gpkg` (`zoneID`, `employees`, and by firms / public / non-profit) in the network's CRS. When present it is the WORK attraction. `python pipeline/employment_istat.py --city Torino --procom 1272` |
| `street_corridors.py` | writes `<City>_streets.csv`: for every `edgeID` of `<City>_edges.gpkg`, the street it belongs to (`street_id`, `street_name`, `street_role`), from walkspace's `street_corridors` - a corso with its controviali and sidewalks, or a pedestrian street with its arcades, is one street. Reads the network and never rewrites it, so edge IDs stay valid; re-run after a network rebuild. Not read by the sim; for per-street volumes and lighting. `python pipeline/street_corridors.py --city Torino` |
| `drop_duplicate_centrelines.py` | writes a copy of a built city (`--out`, e.g. `Torino_sidewalks`) without the road centrelines that have sidewalks drawn along both sides (walkspace's `sidewalk_coverage`, 80% of the length), editing the layers instead of rebuilding them: surviving edges and nodes keep their IDs. A centreline goes only if its ends stay joined within 1.5x its length or +50 m; dead-end stubs under 25 m the removal leaves go too; pseudo-nodes it creates are dissolved where both edges carry the same attributes, keeping the longer edge's ID. Carries over the lit edges, the directional lighting lookup and the street isovists; copies the layers that do not depend on the network. The shipped `Torino_sidewalks` was made with cityImage 2.x's coverage, which counted any walkway beside the road (1,558 centrelines, 60.7 km, removed; 41,893 -> 39,265 edges); walkspace's counts drawn sidewalks only and finds fewer candidates (747 against 2,001). Re-run `street_corridors.py --city <out>` after. |
| `inbound_commuters_istat.py` | **ISTAT adapter**: the 2011 commuting matrix (`matrici_pendolarismo_2011.zip`, into `inputData/<City>/istat_pendolarismo_2011/`) → `<City>_inbound_commuters.csv`, everyone who lives elsewhere and works or studies in the city. Generic schema, which any national adapter must write: `origin_id`, `origin_x`/`origin_y` (centroid in the network CRS), `motive` (`work`/`study`), `mode` (`train`, `tram`, `metro`, `bus`, `coach`, `works_bus`, `car_driver`, `car_passenger`, `motorbike`, `bicycle`, `walk`, `other`), `leave_from_min`/`leave_to_min`, `journey_from_min`/`journey_to_min`, `female`, `people`. ISTAT's open-ended bands become minutes here (before 7:15 from 6:00, after 9:14 to 10:30, over an hour to 90 min). `python pipeline/inbound_commuters_istat.py --city Torino --procom 1272` |
| `rail_reach.py` | **generic**: one or more rail GTFS feeds (`--gtfs`, default `inputData/<City>/rail_gtfs/*.zip`; `route_type` 2 or 100-199) → `<City>_rail_stations.csv` (the feeds' stations inside the network, merged within 300 m and snapped) and `<City>_rail_reach.csv` (for each origin of `--origins`, default the inbound commuters, the city stations its trains call at, and how many trains). A train commuter alights at the reachable station nearest its workplace. Torino: Regione Piemonte regional trains (CC-BY 2.5) + SFM 2014-2016 (the last open SFM feed); pass `--source` for each feed so the provenance says where it came from |
| `parking.py` | **generic**: parking structures (`--parking`, a CSV with `lat`/`lon` or any vector file, capacity in `--capacity-column`; OpenStreetMap multi-storey and underground car parks with a `capacity` tag when omitted) and the zone where a car is left in one (`--zone`, any polygon layer, `zip://` included) → `<City>_parking.csv` and `<City>_restricted_zone_nodes.csv`. A car driven into the zone is parked within the structures' capacity and the rest walked; elsewhere it is left at the door |
| `accommodation.py` | **generic**: tourist accommodation (`--accommodation`, a CSV with `lat`/`lon` and `beds`, or any vector file; OpenStreetMap `tourism` = hotel, hostel, guest_house, motel, apartment when omitted, beds from the `beds` tag, twice `rooms`, else `--default-beds`) → `<City>_accommodation.csv`, beds per establishment snapped to a node. The night's tourists sleep there in proportion to the beds |
| `accommodation_torino.py` | **Turin adapter** for `accommodation.py`: the Regione Piemonte register of accommodation (six tables, Comune di Torino open data, CC-BY, 2020), cached in `inputData/Torino/accommodation/register/`, → `inputData/Torino/accommodation/accommodation.csv`. A third of the beds have no coordinates; each type's located establishments are scaled up to the type's total. No short-term lets |
| `sights.py` | **generic**: the POIs whose `tourism` tag is a sight (attraction, museum, gallery, viewpoint, zoo, theme_park) plus `--visitors` (a CSV of counted sites: `name`, `lat`, `lon`, `visitors`, each replacing the POIs within `--merge-metres`) → `<City>_sights.csv`, yearly visitors per sight, the SIGHTSEEING attraction. An uncounted sight weighs `--default-visitors` (10,000, unsourced). Torino: the nine most visited museums in the city, Osservatorio Culturale del Piemonte 2023, in `inputData/Torino/sights/visitors.csv` |
| `street_isovists.py` | writes `<City>_street_isovists.csv`, how open each street is (smallest and mean isovist area) and how many corners along it hide what is beyond, from walkspace's `street_isovists` over the building footprints, plus a GeoPackage and two maps for inspection. Read by the night module's enclosure cost. Keyed by `edgeID`: re-run after a network rebuild. `python pipeline/street_isovists.py Torino --workers 8` |
| `parking_5t_torino.py` | **Turin adapter** for `parking.py`: downloads 5T's parking structures (`get_pk`, CC-BY) as `inputData/Torino/parking/parking.csv` and the Comune's ZTL perimeters (`ztl_geo.zip`); then run `parking.py --parking ... --zone zip://...` |
| `active_frontages.py` | writes `<City>_edges_with_frontages.gpkg` to `inputData/<City>/` — **optional**, not yet read by the sim; run directly |

## Filename contract

Outputs the sim loads (`<City>_edges_illuminated_continuous.gpkg`, `<City>_censusData.gpkg`,
`<City>_directional_lighting_lookup.csv`) must match the Java readers, which use
`Pars.cityName`. Get the city name wrong and the sim silently falls back (e.g. `mean_lux`
defaults to 0).

## Lighting: what is settled and what is not

**Done, and pending a re-run to take effect.** Four of the five findings of the September 2026
lighting audit are now in the code, and none of them changes a single lux value until
`03_street_lights.py` is re-run.

- **A building no longer occludes the lamp mounted on it.** A wall bracket or an arcade fixture
  whose point falls up to `ARCADE_DEPTH_M` (5 m) inside a footprint lights the street in front of
  it, while a lamp deeper inside the block stays occluded. On Torino that is **5,092 of the 5,873
  lamps inside a footprint**, which until now contributed nothing at all. The occlusion test is
  `crosses()` rather than `intersects()`, so a sight line grazing a corner no longer blocks.
- **Mounting height is imputed from the support, not from the optics.** `altezza_palo_m` is missing
  for 100% of `solo apparecchio in distinta` (31,435 lamps) and 100% of `non determinato` (6,661) -
  no pole, no pole height - against 11.7% of the lamps that do stand on one, so **45% of the
  inventory runs on an imputed height** and the old `uso_ottica` median mixed the two populations.
  `impute_mounting_height` now groups by `tipo_supporto`: a support type with some measured heights
  supplies its own median, and a support type with **none** has no pole to measure, so it takes
  `NO_POLE_HEIGHT_M`. Stated as a rule rather than as a list of Italian labels, so it carries to
  another city's inventory.
- **`NO_POLE_HEIGHT_M = 4.0` is an assumption and is labelled as one.** There is no source for it;
  what the audit establishes is only that it is **not** the ~9 m pole median, since an arcade or
  wall fixture hangs at roughly 4 m and height enters the illuminance law twice. Every lamp now
  carries an `altezza_source` column (`measured` / `support_median` / `no_pole_assumed` /
  `global_median` / `default`), so how much of a city's lighting rests on an assumption is counted
  in the output and printed by both step 2 and step 3 rather than being invisible.
- **A missing height now fails in step 3.** `03_street_lights.py` raises instead of filling 9.0,
  matching the guard it already applied to a missing `downward_intensity_cd`. Safe because step 2
  assigns every lamp a height above — its ladder still ends with `DEFAULT_HEIGHT_M` (9.0) rather
  than failing, so a thin inventory yields a lighting layer instead of nothing, and that last resort
  is counted in `altezza_source`, warned about by name, and reported again by step 3 before it
  computes anything. What made the old behaviour a defect was never the number: it was that the
  number was invisible and reached 45% of Turin's lamps through the wrong grouping.
- **`04_directional_lighting.py` reads 15 m ahead instead of 12 m**, per Fotios, Yang & Uttley
  (2015), whose 10.3 m is the measured fixation distance and 15 m the recommended observation
  distance.

**All of it took effect on 16 September 2026**, when the step was re-run over Torino. Against the
14 September layer, under the same `"mixed"` physics: mean `mean_lux` rose 22.88 -> 25.57, the
*median* per-edge ratio was 0.9993 - so the typical street did not move at all - and 618 edges
(1.4%) crossed the 5 lux service line. What moved are the arcade and wall-bracket lamps that had
been occluding themselves. The canonical layer was then rebuilt again under the two decisions
below.

### The falloff law: chosen by measurement, 16 September 2026 - `"isotropic"`

`lighting.py` used to derive intensity as `F/pi`, the on-axis value of a **Lambertian** emitter,
and then propagate it with the **isotropic** law `E = I h / D^3` - a Lambertian's peak intensity
applied in every direction. The pairing is now explicit and selectable, so a lux value always says
which physics produced it, and both step 2 and step 3 print `describe_law()` beside their numbers:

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

- **`isotropic` is `mixed` with the honest divisor and nothing else.** Same propagation, so the same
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

The middle factor in `I_down = lamp_lumens * X / normalisation` is the share of **lamp** lumens the
**luminaire** emits downward - the downward light output ratio, a quantity EN 13032-1 defines by
measuring the luminaire under standardised conditions. What used to be there was a **utilisation
factor**, 0.3-0.6 by free-text `uso_ottica` label: utilance is the share of luminaire flux landing
on the *carriageway*, and it depends on mounting height, road width and overhang. The propagation
law already computes how much light reaches a point, so a utilance multiplied in as well charges
the same geometry twice.

Two facts bound DLOR for Turin where nothing bounded the utilisation factor:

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

Mean 0.898, against the old mean utilisation factor of 0.470. **The four values are still
engineering judgement** and step 2 says so; what changed is that they are judgements about a defined
quantity with a regulatory bound on one side, rather than numbers attached to a label.

**The two changes very nearly cancel, and that is the finding.** Isotropic halves the level, DLOR
multiplies it by 1.91, and the canonical layer lands on top of the one they replaced:

| Torino layer | `mean_lux` | `pct_unlit` mean | fully lit | edges under 5 lux |
|---|---|---|---|---|
| 14 Sep, mixed + utilisation factor, pre-fix | 22.88 | 12.05 | 80.8% | 10.2% |
| 16 Sep, mixed + utilisation factor | 25.57 | 11.09 | 81.6% | 9.4% |
| **16 Sep, isotropic + DLOR (canonical)** | **24.84** | **11.35** | **80.4%** | **9.6%** |

So the old level was roughly right for two wrong reasons pointing in opposite directions, and it is
now the same level for reasons that can be checked one at a time. Nothing in `NightPars` has to move
with it: `darkSpotLuxThreshold` (5 lux) and the drawn `lightSensitivityThreshold` still sit in the
same place relative to the city.

### How much rests on `NO_POLE_HEIGHT_M`: measured, 16 September 2026

It has no source (see **Still open** below), so what there is instead is a bound. Same everything
else, the whole pipeline re-run at three values of the height given to the 38.2% of Turin's lamps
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

1. **The arcade depth is a judgement, not a measurement.** 5 m is where Turin's portico depth and
   the observed distribution meet (median 1.6 m inside, 87% within 5 m, 316 lamps deeper than 10 m).
   A different city needs a different number, and no data here says what it should be.
2. **`NO_POLE_HEIGHT_M` still wants a source, but it is now bounded.** 4 m is an order of magnitude
   for a wall or arcade fixture, and it sets the height of 38.2% of Turin's inventory. The sweep
   above says the aggregate barely notices between 3 m and 6 m. **What was checked on 16 September
   2026, so nobody checks it twice:** EN 13201 and UNI 11248 classify roads and set maintained
   illuminance and prescribe no mounting height; CEI 64-8/7 section 714 (replacing CEI 64-7) gives
   a floor rather than a value — a luminaire whose lamp is reachable without a tool must be above
   2.8 m; Regione Piemonte L.R. 31/2000 Allegato A punto 1(d) constrains the spacing-to-height
   *ratio* (> 3.7) and so fixes neither term alone. **The one source that plausibly settles it and
   has not been read is Turin's own PRIC**, whose "fascicolo completo apparecchi" is a 79.9 MB PDF
   on `comune.torino.it`. The inventory cannot answer it: all three support types with no measured
   height have *no* measured height at all, so there is nothing to impute from.
   `DEFAULT_HEIGHT_M` (9.0) wants a source no less, but it is the last rung and should reach
   nothing on a real inventory — if `altezza_source` ever reports `default` on a city you care
   about, that city's step-2 output is the thing to fix, not this constant.
3. ~~**`utilization_factor` has no source.**~~ **Replaced by DLOR, 16 September 2026** — see above.
   The remaining judgement is the four per-class values, which is a smaller and better-posed
   question than the one it replaced: a per-luminaire IES/LDT file answers it, and answers the
   falloff law at the same time.
4. ~~**The occlusion loop is why nobody re-runs this.**~~ **Done 16 September 2026.** Step 3 is
   bulk array work now: one vectorised `line_interpolate_point` for the 1.08M sample points, one
   KD-tree query per block of points, and one bulk `STRtree` `crosses` query per block of sight
   lines, in place of a `LineString` constructed and index-queried per point-lamp pair. **The answer
   is unchanged** - `verify_step3.py` reruns the old per-pair loop beside it over a random slice of
   the real city and compares element by element; the worst absolute difference over 59,643 points
   was 4.5e-12 lux, which is summation order. A full Torino run is **about 10 minutes**, so three
   falloff laws and two mounting heights were run in one afternoon instead of none being run at all.
