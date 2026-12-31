# Busan

The city was prepared in December 2026 for exploratory purposes, with specific scripts (commit `c466e1d`, folder `pipeline/`). It can be used with the night module, but the model has not been calibrated for it, and the results should not be considered representative of the city.

The data come from a local dataset, `PedSim_data_busan_v1` (EPSG:5179).

| Layer | Source |
|---|---|
| street network | road centrelines, without information on pedestrian access; largest connected component |
| street lamps (65,843) | security lights of the entire city (30 W and 5 m, assumed) and street lights of Suyeong-gu (power from the dataset; 8 m, assumed) |
| street lighting | 16 closest lamps within 75 m, 100 lm/W, without considering the losses of the luminaire and the obstruction of the buildings |

Census, buildings, points of interest, barriers and isovists are not available: homes, workplaces and destinations are uniformly distributed.

Betweenness centrality, districts and gateways are not computed: `Bc_Rd` contains the number of street segments at the node; `district` and `gateway` are 0. Public transport stops are not available, and `networkCircuityFactor` is assumed to be 1.3.

## Preparing the data again

The current scripts can be used (see [`pipeline/README.md`](../../../../pipeline/README.md)), although this has not been done yet:

* `00_city_preparation.py`, with the area provided as `inputData/Busan/Busan_extent.gpkg`;
* `night/build_lighting.py`, from `Busan_streetlights.gpkg`. The script assumes 70 lm/W and a downward ratio of 0.80, therefore each lamp provides 44% less light than in the current layer;
* `night/street_isovists.py`.

Since the `edgeID`s change, lighting and isovists should be computed after the network.
