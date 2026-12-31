# Torino

Municipality of Torino (EPSG:3003), prepared with the scripts in [`pipeline/`](../../../../pipeline/README.md). The network is based on sidewalks: when the sidewalks of a road are mapped, the centreline of the road is not included (see [Sidewalks and roads](../../../../pipeline/README.md#sidewalks-and-roads)). It includes 36,258 segments and 24,131 nodes (2,209.7 km), and was prepared with cityImage 3.3.0 and walkscape 0.7.0, from the OpenStreetMap data of December 2026.

In the versions of the repository before 2.0.0 was finalised, two networks were available, `Torino` (41,893 segments) and `Torino_sidewalks` (39,265 segments). Their `edgeID`s and `nodeID`s do not correspond to the current ones.

| Layer | Source |
|---|---|
| street network, barriers, points of interest, buildings | OpenStreetMap (© OpenStreetMap contributors, ODbL) |
| census | ISTAT, 2021 census sections |
| employment | ISTAT, census of industry and services, 2011 |
| inbound commuters | ISTAT, commuting matrix, 2011 |
| railway stations | GTFS of the regional trains, Regione Piemonte (CC-BY 2.5); GTFS of the metropolitan railway service, 2014-2016 (5T/GTT) |
| public transport stops | GTFS; publisher not documented |
| car parks, limited traffic zone | 5T (CC-BY); Comune di Torino |
| tourist accommodation | Regione Piemonte, register of accommodation, 2020 (CC-BY) |
| tourist attractions | OpenStreetMap; Osservatorio Culturale del Piemonte, 2023 |
| street lighting | inventory of the street lamps of Torino (`puntiLuce`); publisher and date not documented |
| isovists, streets | computed from the network and the buildings |

The heights of the buildings are not available, therefore sight lines and landmarks are not computed, and the route choice models based on landmarks cannot be used.

`Torino_provenance.json` documents settings, versions of the libraries, input and output files.
