# PedSimCity

**An Agent-Based Model for simulating pedestrian movement in large urban areas**

[![Tests](https://github.com/g-filomena/PedSimCity/actions/workflows/test.yml/badge.svg)](https://github.com/g-filomena/PedSimCity/actions/workflows/test.yml)
[![License](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0.en.html)
![Java 21](https://img.shields.io/badge/Java-21-orange.svg)

![Street lighting in Turin as the night module reads it](figures/torino_street_lighting.jpg)
*Night module: mean illuminance along the streets of Turin, computed from the inventory of the street lamps.*

This model simulates the movement of pedestrians across the street network of large urban areas. The novelty of the model lies in the inclusion of cognitive representations of space (cognitive maps) in the behavioural architecture of the pedestrian agents.

More specifically, a computational approach to Kevin Lynch's *The Image of the City* (see the related paper in [Cities](https://doi.org/10.1016/j.cities.2019.01.006)) is employed to incorporate salient urban elements - landmarks, regions and barriers - in the cognitive maps of the agents, alongside the perception of distances and angular relationships between street segments. These elements shape the route choice behaviour of the agents, that is how they formulate a route between an origin and a destination.

The route choice model can be used on its own, to compare route choice strategies, or along with the following components:

* **Population**: agents are generated from census data, by zone, age, occupation and sex. Inbound commuters and tourists can be included.
* **Daily activities**: agents work, study, have lunch, shop and spend their free time. Destinations are chosen on the basis of their attractiveness, distance and habit.
* **Mode of transport**: trips can be walked or made by public transport, car or other modes. In the latter cases, only the walking parts are simulated, e.g. between home and the stop.
* **Night**: after dark, agents consider street lighting, parks, water and the presence of other people in their route choice. Women and men can be compared by means of paired agents, which only differ in their vulnerability.
* **Learning**: agents build their cognitive map while walking, and gradually forget the streets that they do not use.

Runs with the same seed produce the same results.

## Quick start

The model requires **JDK 21**, **Maven 3.9+** and **[Git LFS](https://git-lfs.com)**, used to store the data of the cities.

```bash
git clone https://github.com/g-filomena/PedSimCity.git
cd PedSimCity
git lfs pull

# one day in Turin, night module, 0.1% of the residents (about 850 agents)
mvn compile exec:java@night -Dexec.args="--cityName=Torino --days=1 --percentage=0.001"
```

The results are saved in `outputs/`. To follow the simulation in the browser, use `mvn compile exec:java@night-website`.

The parameters of the modules can be set as `--name=value`. Default values for a city can be defined in `src/main/resources/<City>/<City>.properties`; the command line has priority over them.

## Modules

PedSimCity is organised in modules, which extend `core`. Each module has its own README.

| Module | Description |
|---|---|
| [`core`](src/main/java/pedsim/core/README.md) | simulation engine, cognitive maps, route choice, movement, dashboard |
| [`activity`](src/main/java/pedsim/activity/README.md) | population, daily activities, destination and mode choice, commuters and tourists |
| [`night`](src/main/java/pedsim/night/README.md) | extends `activity`: walking after dark, street lighting, vulnerability |
| [`learning`](src/main/java/pedsim/learning/README.md) | extends `activity`: formation and decay of individual cognitive maps |
| [`cityImage`](src/main/java/pedsim/cityimage/README.md) | extends `core`: route choice experiments with landmarks, regions and barriers |
| [`empirical`](src/main/java/pedsim/empirical/README.md) | extends `core`: agents based on empirical data on route choice behaviour (Münster) |

| Module | headless | browser dashboard |
|---|---|---|
| night | `mvn compile exec:java@night` | `mvn compile exec:java@night-website` |
| activity | `mvn compile exec:java@activity` | `mvn compile exec:java@activity-website` |
| learning | `mvn -Plearning compile exec:java@learning` | `mvn -Plearning compile exec:java@learning-website` |
| cityImage, empirical | `mvn -Pcityimage-empirical compile exec:java -Dexec.mainClass=...` | - |

By default, only `core`, `activity` and `night` are compiled. To compile all the modules, use `mvn -Pall-modules compile`.

### Route choice experiments (cityImage)

The cityImage module allows executing the experiments of the papers listed below. The experiment is chosen with `--stringMode`:

```bash
mvn -Pcityimage-empirical compile exec:java \
  -Dexec.mainClass=pedsim.cityimage.launcher.CityImageLauncher \
  -Dexec.args="--cityName=Muenster --stringMode='Testing Urban Subdivisions'"
```

The available experiments are:

1. *Testing Landmarks*.
2. *Testing Urban Subdivisions*.
3. *Testing Specific Route Choice Models*.
4. *Empirical ABM*.

Each experiment comes with a pre-defined set of parameters; `--numberTripsPerAgent` and `--jobs` can be used to change the number of trips and runs. To run the model for specific origins and destinations, use `--testingSpecificOD=true` along with `--originsTmp` and `--destinationsTmp` (nodeIDs, separated by a comma).

## Cities

| City | Data | Modules or experiments |
|---|---|---|
| [Torino](src/main/resources/Torino/README.md) | census, employment, POIs, street lighting, transit stops, car parks, tourist accommodation | activity, night, learning |
| [London](src/main/resources/London/README.md) | districts, barriers, POIs, lengths of observed walks; the buildings cannot be distributed | route choice, without landmarks |
| [Melbourne](src/main/resources/Melbourne/README.md) | official building footprints, landmarks, sight lines, barriers | route choice |
| [Barcelona](src/main/resources/Barcelona/README.md) | buildings, POIs, sight lines, barriers | learning, route choice |
| [Münster](src/main/resources/Muenster/README.md) | landmarks, barriers, the groups of a route-choice survey | empirical, route choice |
| [Paris](src/main/resources/Paris/README.md) | network, districts, barriers | urban subdivisions |
| [Liverpool](src/main/resources/Liverpool/README.md), [Busan](src/main/resources/Busan/README.md) | street network, partial data | night (exploratory) |

The sources of the data are described in the README of each city.

### Other cities

The data for other cities can be prepared from OpenStreetMap and, when available, official data, by means of a set of Python scripts based on [cityImage](https://github.com/g-filomena/cityImage) and [walkscape](https://github.com/g-filomena/walkscape):

```bash
conda env create -f pipeline/environment-prep.yml
conda activate pedsimcity-prep
pip install -U "cityImage>=3.3,<4" "walkscape[streets]>=0.7,<0.8"
python pipeline/00_city_preparation.py --city Bologna --place "Bologna, Italy"
```

Raw data should be placed in `inputData/<City>/`. The resulting layers are saved in `src/main/resources/<City>/` and used by passing `--cityName=<City>`. Census, street lighting and public transport require additional steps, see [`pipeline/README.md`](pipeline/README.md).

## Outputs

Each run saves in `outputs/` the pedestrian volumes by street segment and hour, the trips with their routes, the cognitive maps and a set of diagnostics by trip. Volumes and routes are saved as GeoPackage and CSV files and can be joined to the street network by `edgeID`.

For runs with many agents, `--exportHtmlDashboard=false` is recommended; `--exportRoutes=false` excludes the geometries of the routes.

### REST API

The commands ending in `-website` start a server on `http://localhost:8081` and open the dashboard.

| Endpoint | Description |
|---|---|
| `GET /api/state` | current state of the simulation: agents, statistics, module |
| `GET /api/roads` | street network (GeoJSON) |
| `GET /api/modules` | available modules and their parameters |
| `POST /api/start` | start a simulation, e.g. `{"module":"night","cityName":"Torino","days":1}` |

## Studies built with PedSimCity

- **Landmarks** (London): *Modelling the effect of landmarks on pedestrian dynamics in urban
  environments*, [Computers, Environment and Urban Systems](https://doi.org/10.1016/j.compenvurbsys.2020.101573) (2021).
  Code: tag `ceus-2021`. Simulation outputs and analysis: [Zenodo](https://doi.org/10.5281/zenodo.4308442).
- **Regions and barriers** (London, Paris): *Perception of urban subdivisions in pedestrian
  movement simulation*, [PLOS ONE](https://doi.org/10.1371/journal.pone.0244099) (2020).
  Code: tag `plos-one-2020`. Simulation outputs and analysis: [Zenodo](https://doi.org/10.5281/zenodo.4318920).
- **Empirical ABM** (Münster): *Empirical characterisation of agents' spatial behaviour in
  pedestrian movement simulation*, [Journal of Environmental Psychology](https://doi.org/10.1016/j.jenvp.2022.101807) (2022).
  Code: tag `jenv-2022`. Simulation outputs and analysis: [Zenodo](https://doi.org/10.5281/zenodo.6574818).
- **Night** (Turin): *walking after dark, street lighting and differences between women and men*,
  [pedsimcity.inclusivestreets.org](https://pedsimcity.inclusivestreets.org).

The outputs and the analysis of the first three studies are also available in [PedSimCity-Evaluation](https://github.com/g-filomena/PedSimCity-Evaluation) (archived).

The model is documented following the ODD protocol, see [`docs/odd/`](docs/odd/).

## Citing

If you use PedSimCity, please cite the software (see [`CITATION.cff`](CITATION.cff)) and the paper related to the part of the model that you used.

## Development

| Path | Contents |
|---|---|
| `src/main/java/pedsim/<module>/` | Java source, one folder per module |
| `src/test/java/` | JUnit 5 tests |
| `src/main/resources/<City>/` | layers read by the simulation, `<City>_<layer>.gpkg` |
| `inputData/<City>/` | raw data |
| `pipeline/` | Python scripts for preparing the data, one folder per module |
| `analysis/` | notebooks and scripts for analysing the results |
| `scripts/` | launchers |

The unit tests can be executed with `mvn test`; those that use the data of a city with `mvn test -Pslow-tests -Pall-modules`.

The Java code is formatted with [Spotless](https://github.com/diffplug/spotless) (google-java-format), either through the git hooks (see [`.githooks/README.md`](.githooks/README.md)) or with `mvn spotless:apply`.

PedSimCity is built on [MASON](https://cs.gmu.edu/~eclab/projects/mason/),
[GeoMason-light](https://github.com/g-filomena/GeoMason-light) and
[JTS](https://github.com/locationtech/jts).

## License

[GPL-3.0](LICENSE). Developed by Gabriele Filomena and colleagues, Department of Geography and
Planning, University of Liverpool.
