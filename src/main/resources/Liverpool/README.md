# Liverpool

The city was prepared in December 2026 for exploratory purposes, with specific scripts (commit `c466e1d`, folder `pipeline/`). It can be used with the night module, but the model has not been calibrated for it, and the results should not be considered representative of the city.

The area corresponds to the Liverpool City Region: Liverpool, Halton, Knowsley, Sefton, St Helens and Wirral (EPSG:27700).

| Layer | Source |
|---|---|
| street network (237,843 segments) | OpenStreetMap (Geofabrik, Merseyside and Cheshire), without motorways, trunk roads and busways; the access tags are incomplete |
| census (1,003 zones; 1,551,758 residents) | 2021 census, by LSOA. `female_pct` refers to all the residents; students are aged 15-24, retirees 65 and over |
| employment (200 zones) | Business Register and Employment Survey, 2023 (extracted in May 2025), by 2011 MSOA |
| points of interest, buildings | OpenStreetMap (Geofabrik); only the 6,375 buildings with an activity, without landmark scores |
| isovists | 64 rays of 100 m, every 20 m, on all the building footprints; not available for 943 segments |
| barriers, crossings, pedestrian signals | not documented; crossings and signals are not used by the model |

The street lighting was computed from the 182,041 lamps of OS NGD, with a power of 100 W and a height of 9 m, and is not included in the repository. The column `lit` of the network is always 0 and does not provide information on the lighting.

Betweenness centrality, districts and gateways are not computed: `Bc_Rd` contains the number of street segments at the node; `district` and `gateway` are 0. Public transport stops are not available, and `networkCircuityFactor` is assumed to be 1.3.

## Preparing the data again

The current scripts can be used (see [`pipeline/README.md`](../../../../pipeline/README.md)), although this has not been done yet:

* `00_city_preparation.py`, with the area provided as `inputData/Liverpool/Liverpool_extent.gpkg`;
* `activity/01_census_ons.py` and `activity/employment_bres.py`, with `--authorities "Halton,Knowsley,Liverpool,Sefton,St. Helens,Wirral"`;
* `night/build_lighting.py`, from `Liverpool_streetlights.gpkg`, which needs to be provided;
* `night/street_isovists.py`.

Since the `edgeID`s change, lighting and isovists should be computed after the network.
