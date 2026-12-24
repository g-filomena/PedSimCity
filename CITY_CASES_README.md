# Liverpool and Busan

Two exploratory cases for the night module, prepared in December 2026. They run, and the
dashboard's city selector includes both, but neither is calibrated: do not read their results as evidence
on Liverpool or Busan, nor compare the two, because their data do not cover the same things.

## Running them

With Java 21 and Maven installed:

```sh
MAVEN_OPTS='-Xmx8g' mvn compile exec:java@night-website
```

Open the address printed by the server, select the city, and start with a small number of agents.
Selecting Liverpool sets the agent fraction to 0.00002 of its census population, roughly 31 agents; Busan
has no population layer and takes 0.01 of the population given on the dashboard. The city layers are in Git
LFS: fetch those of the city before running it.

## What the layers are

The layers were built by scripts written for each city, which are no longer in the repository: they are at
commit `1677c38`, in `pipeline/`, with their notes (`LIVERPOOL_LCR.md`,
`LIVERPOOL_EMPLOYMENT_ENCLOSURE.md`, `BUSAN.md`).

**Liverpool** is the Liverpool City Region: Liverpool, Halton, Knowsley, Sefton, St Helens and Wirral
(EPSG:27700).

| Layer | Source |
|---|---|
| network, 237,843 edges | Geofabrik extracts of Merseyside and Cheshire, without motorways, trunk roads and busways; the extracts lack the full access tags of OSM |
| `Bc_Rd`, `district`, `gateway` | placeholders: the number of streets at the node, and 0 |
| census, 1,003 zones, 1,551,758 residents | 2021 census by LSOA; `female_pct` is over all ages, students and retirees are the residents of 15-24 and of 65 and over |
| employment, 200 zones | employees by 2011 MSOA, 2023, Business Register and Employment Survey (extract of May 2025) |
| POIs, buildings | the same Geofabrik extracts; the buildings are only the 6,375 tagged with an activity, without landmark scores |
| street isovists | 64 rays of 100 m every 20 m, over all the building footprints; 943 edges have no observation |
| lit edges, directional lookup | **not in the repository**: computed from 182,041 lamps of the OS NGD inventory, with assumed power (100 W) and height (9 m). Without the two files in `src/main/resources/Liverpool/` the model uses its fallback; the network's `lit` is 0 everywhere and says nothing about lighting |
| barriers, crossings, pedestrian signals | no record of how they were built; the model does not read the crossings and the signals |

**Busan** comes from a local bundle, `PedSim_data_busan_v1` (EPSG:5179).

| Layer | Source |
|---|---|
| network | road centrelines, with no evidence that people can walk on them; only the largest connected part |
| `Bc_Rd`, `district`, `gateway` | placeholders, as in Liverpool |
| lamps, 65,843 | security lights of the whole city (assumed 30 W, 5 m) and the street lights of Suyeong-gu only (reported power, assumed 8 m) |
| lit edges, directional lookup | the 16 nearest lamps within 75 m, at 100 lm/W and with no loss in the luminaire; buildings do not block the light |

Busan has no census, buildings, POIs, barriers or street isovists: homes, workplaces and destinations are
spread evenly. Neither city has transit stops. `networkCircuityFactor` is set to 1.3 in both, not measured.

## Rebuilding them

The general pipeline (`pipeline/README.md`) replaces those scripts:

| Layer | Script |
|---|---|
| network, districts, barriers, buildings, POIs | `pipeline/00_city_preparation.py`, with the area as `inputData/<City>/<City>_extent.gpkg` |
| census, employment (Liverpool) | `pipeline/activity/01_census_ons.py` and `employment_bres.py`, with `--authorities "Halton,Knowsley,Liverpool,Sefton,St. Helens,Wirral"` |
| lighting | `pipeline/night/build_lighting.py`, from `<City>_streetlights.gpkg` |
| street isovists | `pipeline/night/street_isovists.py` |

Neither city has been rebuilt this way yet. A rebuild changes the `edgeID`s, so the lighting and the
isovists must be computed again after it. Liverpool's lamps have to be put back in
`inputData/Liverpool/`. Busan's are shipped, but the general adapter assumes 70 lm/W and a downward ratio
of 0.80 for them, so each gives 44% less light than in the shipped layer.
