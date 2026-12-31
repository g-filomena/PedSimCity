# Changelog

## 2.0.0

Changes since version 1.22 (February 2024). The structure of the model, the data of the cities and the parameters have changed: the results obtained with the versions 1.x are not reproduced. The code of the published studies is available at the tags `plos-one-2020`, `ceus-2021` and `jenv-2022`.

### Structure

* The model is divided into `core` and the modules `activity`, `night`, `learning`, `cityimage`, `empirical` and `social`.
* Java 21 is required. The dependencies are managed with Maven.
* The model is described on the basis of the ODD protocol in `docs/odd/` (the learning module is not described yet).

### Population and trips

* The population is generated from the census. Agents have a home, a sex, a role (worker, student, retiree or other) and a daily programme.
* Destinations are chosen on the basis of their attraction (number of employees, points of interest, tourist attractions) and of their distance.
* For each trip, agents choose whether to walk, travel by public transport or drive.
* Inbound commuters and tourists are included, when the corresponding data are available.

### Route choice

* The search based on angular change is performed on the primal graph.
* Agents who do not know a sufficient part of the network to reach the destination use the entire network. The separate parts of the network known by an agent are connected by means of the shortest routes between them.
* `night`: after dark, the cost of a street depends on street lighting, parks and water, enclosure and the presence of other people. Agents do not know the lighting of all the streets and may change route when a street is darker than expected.
* `learning`: agents acquire and forget knowledge of the city as they walk.

### Data

* The data are read from GeoPackage files, one folder for each city, named `<City>_<layer>`.
* New cities: Torino, Melbourne, Barcelona, Liverpool and Busan. London was prepared again. The sources are described in the README of each city.
* The network of Torino is based on sidewalks: the centreline of a road is not included when its sidewalks are mapped.
* The buildings of London are not included, since the licence of Ordnance Survey does not allow their distribution. The route choice models based on landmarks cannot be used in this city without them.
* A set of Python scripts, in `pipeline/`, prepares the data of a city from OpenStreetMap, census data and local open data, on the basis of cityImage (3.3) and walkscape (0.7).

### Runs

* The same seed generates the same results.
* A parameter that does not exist stops the run.
* The model can be run without the graphical interface, from the command line or on a server.

The calibration and validation of the modules `night`, `learning` and `cityimage` are in progress and are not included in this version.
