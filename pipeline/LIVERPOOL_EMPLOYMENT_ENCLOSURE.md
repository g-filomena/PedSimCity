# Liverpool employment and street enclosure

## Workplace employee counts

`Liverpool_employment.gpkg` contains 2023 workplace employee counts for the six
Liverpool City Region local authorities, by 2011 middle layer super output area
(MSOA). Source: the [NTEM Open Data Bundle](https://zenodo.org/records/21377556),
file `raw/bres_counts/bres_total/bres_msoa_counts_total_2015_2023.csv`, an open
[Nomis BRES](https://www.nomisweb.co.uk/datasets/newbres6pub) extract dated
26 May 2025. We use the first table, **Employees**, total industry, count, 2023.
It is workplace-based, not the number of employed residents. The source notes
that farm agriculture is excluded and figures are rounded. The sum of the
rounded MSOA figures is not an official regional total. Working proprietors are
excluded from the employees measure. Published under Open Government Licence.

The [ONS 2011 MSOA generalised clipped boundaries](https://services1.arcgis.com/ESMARspQHYMw9BZ9/arcgis/rest/services/msoa/FeatureServer/0)
are joined on the MSOA code. The extract is in British National Grid. The
inputs are held locally in `inputData/Liverpool/`; they are not committed by
default. Rebuild with `python pipeline/liverpool_employment.py` after restoring
the inputs named in that script. The layer has 200 matching zones, with no
missing 2023 figures. Three self-intersecting boundaries are repaired while
building the layer. In a spatial check, 184,940 of 186,152 network nodes
intersect an employment zone; the model also assigns nearby nodes within 50 m
or more, so this is not the final count of nodes assigned by the model.
Public BRES data by 2021 LSOA would improve spatial
detail when the Nomis data service is available again.

When loaded, the activity model replaces its work-attraction weights derived
from tagged places with the employee count distributed evenly to network nodes
within or close to each MSOA. Counts do not identify individual workplaces or
working hours. This is a coarse approximation, and does not fix the separate
commuting-mode settings.

## Street enclosure

`Liverpool_street_isovists.csv` is produced by `liverpool_enclosure.py` from
the current Liverpool edge geometries and the full local building footprint
file `inputData/Liverpool/Liverpool_buildings.gpkg`, both EPSG:27700. Each
edge is sampled at evenly spaced segment midpoints, no more than 20 m apart.
From each observer, 64 rays extend at most 100 m, stopped at the first building
footprint. The area of the polygon approximated by the ray lengths is computed;
the minimum valid observer area on each edge is written as `iso_area_min`.
The model uses this field and `edgeID`; the other columns report the numbers
of valid and omitted observers. Observer points inside a building are omitted.
An edge with no valid observer is omitted entirely; the night model currently
treats a missing edge measurement as zero enclosure, not as known open space.

For this network, the completed calculation found 703,579 valid observer points
on 236,900 of 237,843 edges. There are 943 edges with no valid observation;
444 included edges have at least one omitted observer. Of the included edges,
42,449 are below the model's current 5,000 m² enclosure threshold. These
figures describe the geometric approximation, not observed perceptions.

The current cityImage versions available to us lack `street_isovists`, the
function required by Gab's `street_isovists.py`. This is a separate radial
approximation to the same kind of measure, not a verified reproduction of
the Turin processing. Trees, walls, fences, terrain, building heights and
illumination are not included. A limited radius, angular sampling and the
quality or age of buildings and network affect the results. Edges with some
omitted observers may miss the most enclosed location. Edge identifiers and
the layer must be regenerated whenever the walking network is rebuilt.

Rebuild, inspect the resulting file, and only then copy it into the resources
directory. A run does not update the active model file automatically:

```
python pipeline/liverpool_enclosure.py --output outputs/liverpool_enclosure/Liverpool_street_isovists.pending.csv
```

