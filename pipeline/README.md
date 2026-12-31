# Data pipeline

The scripts in this folder prepare the data for the simulation, from OpenStreetMap, census data and local open data. They are based on [cityImage](https://github.com/g-filomena/cityImage) and [walkscape](https://github.com/g-filomena/walkscape).

| Folder | Content | Used in |
|---|---|---|
| `00_city_preparation.py` | base layers of a city | all the modules |
| `core/` | junctions, streets, official buildings | all the modules |
| `cityimage/` | districts and barriers | `cityimage`, `empirical`, `learning` |
| `activity/` | census, employment, commuters, railway stations, car parks, accommodation, tourist attractions | `activity`, `night`, `learning` |
| `night/` | street lighting and isovists | `night` |

Only the street network is necessary to run the simulation. When one of the other layers is not available, the corresponding component of the model is not activated.

**Folders.** Raw data and intermediate files are stored in `inputData/<City>/`; the layers read by the simulation in `src/main/resources/<City>/`. All the files are named `<City>_<layer>`, where `<City>` is the name of the folder and the value of `--city`.

## How to run the scripts

Create the environment (see also the main [README](../README.md)):

```bash
conda env create -f pipeline/environment-prep.yml
conda activate pedsimcity-prep
pip install -U "cityImage>=3.3,<4" "walkscape[streets]>=0.7,<0.8"
python pipeline/dependencies.py    # verifies that the libraries are installed
```

And run, for example:

```bash
python pipeline/00_city_preparation.py --city Torino --place "Torino, Italy" --epsg 3003
python pipeline/activity/01_census_istat.py --city Torino
python pipeline/night/build_lighting.py --city Torino
```

Each script describes its input and output (`--help`). On Windows, the following launchers in `scripts/` ask for the name of the city and run the corresponding script:

| Launcher | Output |
|---|---|
| `build_city.bat` | base layers |
| `build_city_remote.bat` | base layers, computed on a server |
| `build_census.bat` | census layer (Italy) |
| `build_lighting.bat` | street lighting |
| `build_transit_layer.bat` | public transport stops, with the number of departures on a weekday, from a GTFS feed |
| `run_night_comparison.bat` | comparison between two runs of the night module |

The tests can be executed with `python -m pytest pipeline/tests`.

## City preparation

`00_city_preparation.py` is divided into stages, executed in this order:

| Stage | Description |
|---|---|
| `buildings` | footprints, heights and land uses |
| `network` | pedestrian network, junctions, betweenness centrality, dual graph |
| `districts` | regions, identified on the dual graph of the drive network, and gateways |
| `elevation` | elevation of the nodes |
| `barriers` | rivers, parks, railways, main roads, and the street segments along them |
| `pois` | points of interest |
| `sightlines` | 3D sight lines towards the buildings |
| `landmarks` | global and local landmarkness of the buildings |

The output of each stage is saved in `inputData/<City>/prep_staging/` and reused in the following runs. `--stages` executes some of the stages only (e.g. `--stages sightlines,landmarks`); `--force` computes them again. When a stage is computed again, the output of the stages that depend on it is deleted, and these should be executed too.

The place, the EPSG code and the settings that affect the network and the buildings are saved in `inputData/<City>/prep_config.json`, so that they need to be passed only once:

| Setting | Description | Default |
|---|---|---|
| `--network-clip-buffer` | distance from the study area, or from the buildings, at which the network is clipped (m) | 300 |
| `--sidewalk-policy` | how sidewalks and roads are combined (see below) | `sidewalks` |
| `--junction-tolerance` | maximum distance between the nodes of a junction (m) | 15 |
| `--along-water-limit` | maximum distance between the water and the segments along it (m) | 100 |
| `--min-building-area` | minimum area of the buildings to be analysed (m²) | 0 |
| `--districts-place` | OSM place on which the districts are identified, when larger than the study area | |

`--overpass-url` changes the Overpass server used to download the OSM data, e.g. `https://maps.mail.ru/osm/tools/overpass/api`.

### Optional input

These files should be placed in `inputData/<City>/`, in the CRS of the city:

* `<City>_extent.gpkg`: a polygon used for the downloads instead of the OSM place.
* `<City>_studyArea.gpkg`: a polygon that delimits the buildings to be analysed. Otherwise, `--analysis-radius` can be used, or all the buildings are analysed. The buildings outside the area are still considered as obstructions.
* `<City>_officialBuildings.gpkg`: official building footprints, used instead of the OSM ones, with their `height` and `base` when available. Land uses are always derived from OSM.
* `<City>_buildingHeights.gpkg`: polygons with a `height` (and, optionally, a `base`), assigned to the footprints on the basis of their overlap.
* `<City>_DTM.tif`: terrain, for the elevation of the nodes and the base of the buildings.
* `<City>_DSM.tif` or `<City>_DEM.tif`: surface, for the height of the buildings (surface minus terrain).

The OSM tags `height` and `building:levels` are not used. Without heights, the sight lines are not computed; without a DTM, the city is considered flat.

For Great Britain, `core/os_mastermap_buildings.py` prepares the official buildings from a Digimap order of OS MasterMap (Topography Layer and Building Height Attribute).

### Sidewalks and roads

In OSM, the same street may be represented by the centreline of the road and by its sidewalks, mapped as separate lines. When both are included, the network presents parallel routes along the same street, one of which, in the middle of the road, is not walked by pedestrians. The function `pedestrian_network_from_osm` of walkscape distinguishes sidewalks from roads and keeps one representation for each street.

1. Lines are classified on the basis of their OSM tags:
   * *sidewalks*: `footway=sidewalk`, and cycleways open to pedestrians (`foot=yes` or `designated`, or a `segregated` tag);
   * *generic walkways*: other lines with `highway=footway`, `pedestrian`, `path` or `track`. Crossings and plain paths are not considered as sidewalks of a road;
   * *roads*: the remaining lines.
2. For each side of a road, the function verifies whether a sidewalk runs along it: parallel (up to 20°), within 25 m, and for at least 80% of the length of the road (50% when the side is tagged as `separate`). A generic walkway is only considered when it lies at a distance similar to the one observed between sidewalks and roads in the same city.
3. The tags of the road (`sidewalk=both`, `left`, `right`, `separate`, `no`) indicate on which sides a sidewalk is expected.
4. The road is removed when its sidewalks are mapped on all the sides where they are expected, or when it is one of the central carriageways of a boulevard. Otherwise, the road is kept, since it is the only representation of the street.

A road is never removed when this would disconnect the network. The complete set of rules is documented in walkscape.

In the resulting `<City>_edges.gpkg`:

* `highway` and `footway` contain the original OSM tags;
* `ped` indicates whether the tags state that pedestrians can walk along the segment (`yes`) or do not provide any information (`noEvidence`);
* `streetClass` is the class of the street to which the segment belongs. A sidewalk has `highway=footway` regardless of its road; `streetClass` assigns it the class of the latter (e.g. `primary`), so that the simulation can identify the main streets.

`core/street_corridors.py` can be executed afterwards to associate each segment with its street and its role (`carriageway`, `side_road`, `pedestrian_street`, `sidewalk`, `crossing`, `path`). It writes `<City>_streets.csv`, useful to aggregate volumes by street; the simulation does not read it.

The network of Torino included in the repository was prepared in this way. Those of Melbourne and London were prepared with cityImage 2.2.0 and contain both sidewalks and centrelines; they do not have the column `streetClass`, and the simulation uses `highway` instead.

### Junctions

In a network with sidewalks, a junction is represented by several nodes. The nodes within `--junction-tolerance` from each other, and connected by street segments, are assigned the same `junctionID`. The network is not modified, but the following measures are computed by junction:

* betweenness centrality (`Bc_Rd`);
* visibility of the buildings: a building visible from a junction is counted once;
* sight lines: the buildings visible from one of the nodes are visible from all the nodes of the junction.

### Districts and barriers

The districts are identified on the dual graph of the drive network by means of the Louvain algorithm, on the basis of the angular change between segments. Each pedestrian node is then assigned to a district; the nodes connected to another district are gateways.

The barriers are rivers, lakes and coastlines, parks larger than 10 ha, railways and main roads. The two banks of a river are considered one barrier, divided at the confluences. For each street segment, the following columns contain the IDs of the barriers:

* `a_rivers`: water along the segment, namely when no other street lies in between;
* `w_parks`: parks that the segment enters;
* `p_barr`: positive barriers (water and parks);
* `n_barr`: negative barriers (railways and main roads).

`--stages barriers` can also be executed on an existing city, without preparing the network again: the columns above are replaced and the `edgeID`s preserved.

### Landmarks

The landmarkness of the buildings is computed with cityImage, on the basis of their visibility, structural, cultural and pragmatic salience. All the buildings are saved in `<City>_buildings.gpkg`; the simulation selects the landmarks amongst them, on the basis of the scores.

The computation of the sight lines may require several hours in large cities. `--max-sightline-distance` (2000 m by default) limits the distance between nodes and buildings.

### Provenance

`<City>_provenance.json` documents how the layers of a city were prepared: settings, versions of the libraries, input and output files.

When a network is rebuilt, `nodeID`s and `edgeID`s change. The layers that refer to them (e.g. lighting, isovists, stops, car parks) should be prepared again, and the layers can be verified with `mvn test -Pslow-tests -Pall-modules -Dtest=GraphLayersContractTest`. `core/remap_track_nodes.py` assigns a layer of GPS tracks to the new nodes.

### Running the preparation on a server

`scripts/build_city_remote.bat` runs the preparation on a server via SSH, which is recommended for the sight lines:

1. Copy `scripts/server.properties.example` to `server.properties`, in the root of the repository, and fill it in with host, key and folder.
2. Run `scripts/build_city_remote.bat` and indicate city, place, EPSG code and stages. The repository is cloned, or updated, on the server, along with the environment; the input files are uploaded.
3. When the preparation is completed, the layers can be downloaded.

The server uses the version of the code available on GitHub: local changes should be pushed first. The preparation continues when the connection is interrupted; run the launcher again, for the same city, to reconnect.

## Activity

The following scripts prepare the population and the destinations of the activity module. All the layers are optional. For other countries, the same columns should be provided.

| Script | Area | Output | Source |
|---|---|---|---|
| `01_census_istat.py` | Italy | `_censusData.gpkg`: residents by zone, sex and age | ISTAT census sections |
| `01_census_ons.py` | England and Wales | the same | 2021 census (LSOA) |
| `employment_istat.py` | Italy | `_employment.gpkg`: employees by zone | ISTAT census of industry and services, 2011 |
| `employment_bres.py` | England and Wales | the same | Business Register and Employment Survey (MSOA) |
| `inbound_commuters_istat.py` | Italy | `_inbound_commuters.csv`: commuters from other municipalities, by mode and time | ISTAT commuting matrix, 2011 |
| `rail_reach.py` | any | `_rail_stations.csv`, `_rail_reach.csv`: stations, and those reachable from each origin | GTFS |
| `build_transit_layer.py` | any | `_transit_stops.csv`, `_transit_stops.gpkg`: public transport stops, with the number of departures on a weekday | GTFS |
| `parking.py` | any | `_parking.csv`, `_restricted_zone_nodes.csv`: car parks and limited traffic zone | user or OSM |
| `parking_5t_torino.py` | Turin | input of `parking.py` | 5T, Comune di Torino |
| `accommodation.py` | any | `_accommodation.csv`: number of beds | user or OSM |
| `accommodation_torino.py` | Turin | input of `accommodation.py` | Regione Piemonte |
| `sights.py` | any | `_sights.csv`: tourist attractions and visitors | points of interest, user |

`cityimage/vista_walk_lengths.py` computes the lengths of the walking trips in Melbourne from the VISTA travel survey.

## Night

`night/build_lighting.py` executes the following steps. The steps whose output already exists are skipped, unless `--force` is passed.

| Step | Script | Description |
|---|---|---|
| 2 | `02_street_lights_torino.py` | attributes of the lamps, from an inventory with the structure of the one of Turin (`<City>_puntiLuce.gpkg`) |
| 2 | `02_street_lights_generic.py` | the same, from the location of the lamps (`<City>_streetlights.gpkg`), with default power (100 W) and height (9 m) where not available |
| 3 | `03_street_lights.py` | illuminance along the street segments: `<City>_edges_illuminated_continuous.gpkg` |
| 4 | `04_directional_lighting.py` | illuminance in the first 15 m of each segment, by direction: `<City>_directional_lighting_lookup.csv` |

`night/street_isovists.py` computes how open each street is, from the building footprints: `<City>_street_isovists.csv`.

### Computation of the illuminance

The illuminance is computed every 2 m along the street segments, as the sum of the contributions of the surrounding lamps. Lamps obstructed by a building are excluded. A lamp located within a footprint, up to 5 m from its boundary, is considered a wall or arcade luminaire and is not obstructed by that building.

Three falloff laws are available (`--falloff-law`):

| Law | Luminous intensity | Illuminance |
|---|---|---|
| `isotropic` (default) | `F / (2 pi)` | `I h / D^3` |
| `lambertian` | `F / pi` | `I h^2 / D^4` |
| `mixed` | `F / pi` | `I h / D^3` |

The laws were compared on the 44,278 street segments of Turin, with the same lamps and buildings:

| Law | Unlit points per segment (mean) | Segments entirely unlit | Segments entirely lit | Mean illuminance (lux) | Segments below 5 lux |
|---|---|---|---|---|---|
| `isotropic` | 24.3% | 11.4% | 56.3% | 12.72 | 18.5% |
| `lambertian` | 29.3% | 13.1% | 44.5% | 14.80 | 20.5% |
| `mixed` | 11.1% | 7.1% | 81.6% | 25.57 | 9.4% |

`mixed` combines the normalisation of one law with the propagation of the other and overestimates the illuminance. `lambertian` concentrates the light below the lamps, whereas road luminaires are designed to distribute it along the street. `isotropic` was therefore adopted.

To compare two laws, steps 2 and 3 should be executed with the same options. The files are saved in `inputData/<City>/`, with a suffix:

```bash
python pipeline/night/02_street_lights_torino.py --city Torino --falloff-law lambertian --variant lambertian
python pipeline/night/03_street_lights.py --city Torino --falloff-law lambertian --variant lambertian
```

### Assumptions

**Downward light output ratio (DLOR).** The share of the light of a lamp that the luminaire emits downwards. The efficacy of a LED refers to the luminaire, therefore its ratio is 1; that of a discharge lamp refers to the lamp alone. The other values are assumptions:

| Technology | Optic | DLOR | Lamps in Turin |
|---|---|---|---|
| LED | road | 1.00 | 59.9% |
| LED | decorative | 0.85 | 0.1% |
| discharge or unknown | road | 0.80 | 31.1% |
| discharge or unknown | decorative | 0.55 | 8.8% |

With these values, in Turin the mean illuminance is 24.84 lux, 80.4% of the segments are entirely lit, and 9.6% are below 5 lux.

**Mounting height.** The height is missing for 45% of the lamps of Turin. It is assigned on the basis of the support type: the median height of the lamps with the same support or, for supports without a pole, 4 m. The latter is an assumption (38.2% of the lamps); its effect on the results is limited:

| Height without a pole | Unlit points per segment (mean) | Segments entirely lit | Mean illuminance (lux) | Segments below 5 lux |
|---|---|---|---|---|
| 3 m | 11.93% | 79.2% | 25.40 | 9.8% |
| 4 m (default) | 11.35% | 80.4% | 24.84 | 9.6% |
| 6 m | 10.79% | 81.9% | 23.85 | 9.3% |

**Arcades.** The depth of 5 m is based on the arcades of Turin, where 87% of the lamps within a footprint lie within this distance. Other cities may require a different value.

The photometric files (IES/LDT) of the luminaires would be needed to replace the falloff law and the DLOR values with measured ones.
