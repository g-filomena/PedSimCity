# London

Central London (EPSG:27700), prepared with the scripts in [`pipeline/`](../../../../pipeline/README.md). The network contains both the sidewalks and the centrelines of the roads.

| Layer | Source |
|---|---|
| street network (77,288 segments), barriers, points of interest | OpenStreetMap (© OpenStreetMap contributors, ODbL) |
| districts | OpenStreetMap, drive network of Greater London |
| buildings, obstructions, sight lines (not included) | OS MasterMap Topography Layer (June 2026) and Building Height Attribute (October 2025), Ordnance Survey, via EDINA Digimap; land uses from OpenStreetMap |
| elevation, missing heights of the buildings | Environment Agency, LiDAR composite (Open Government Licence v3) |
| `London_distances.csv` | lengths of 255 GPS tracks from GPSies |

The buildings, the obstructions and the sight lines are not included in the repository, since the Educational User Licence of Ordnance Survey does not allow their publication. Without them, the route choice models based on landmarks cannot be used. Users with access to Digimap can prepare them with `core/os_mastermap_buildings.py` and `00_city_preparation.py` (stages `buildings`, `sightlines` and `landmarks`). Alternatively, `00_city_preparation.py` can be run with the OpenStreetMap buildings.

`London_provenance.json` documents stages, versions of the libraries and output files.
