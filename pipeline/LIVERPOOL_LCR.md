# Liverpool City Region night run

This experimental input set covers Liverpool, Halton, Knowsley, Sefton,
St Helens and Wirral. It has been run with PedSimCity's night engine, but it is
not a locally calibrated pedestrian-demand or photometric model.

## Inputs and preparation

- The walking graph and full building footprints come from the local Geofabrik
  Merseyside and Cheshire GeoPackages via `prepare_lcr_offline.py`. The graph is
  projected in EPSG:27700, connected, and has 237,843 edges. The source paths
  are currently specific to this workstation.
- The six-authority extent is `inputData/Liverpool/Liverpool_extent.gpkg`.
  `prepare_lcr_lamps.py` clips the local OS NGD streetlight inventory to this
  extent, retaining 182,041 lamps. `02_street_lights_generic.py` estimates
  per-lamp light using an assumed 100 W, 9 m mounting height, 70 lm/W and
  0.8 downward light output ratio. These are *not measured fixture values*.
- Canonical `03_street_lights.py` produces continuous road-edge lux values;
  `04_directional_lighting.py` produces the directional lookup for night routing.
- `prepare_lcr_pois_offline.py` extracts OSM POIs from both Geofabrik regions.
  `prepare_lcr_activity_buildings.py` exports 6,375 tagged activity buildings
  for workplace and other destination attraction; the full inventory remains
  available for lighting occlusion. No landmark scores or barriers are loaded.
- `01_census_ons_lcr.py` combines ONS 2021 LSOA boundaries with Nomis/ONS
  [TS008 sex](https://www.nomisweb.co.uk/datasets/c2021ts008) and
  [TS007A age bands](https://www.nomisweb.co.uk/census/2021/bulk).
  It yields 1,003 LSOAs and 1,551,758 residents. `female_pct` is an *all-age*
  sex ratio because TS008 does not cross-tabulate age and sex. The 15–24 and
  65+ shares are age proxies for student and retiree personas, not observed
  enrolment or retirement status. ONS small-cell perturbation means independent
  table totals differ slightly.

## Run

For the browser interface, run `mvn compile exec:java@night-website`, then
select **Liverpool City Region (incl. Halton)** in **Simulation Setup → Target
City**. The interface supplies the census total, a 0.0002 sampling fraction
(about 310 agents), and a November start date. Change these for experiments;
the dropdown does not imply the parameters have been locally calibrated.
The large LCR run generates an interactive maps-and-charts page as well as trip
and street-volume exports. Opening that page may take time on this network.

From the repository root, with Java/Maven available:

```sh
MAVEN_OPTS='-Xms1g -Xmx8g' mvn -q compile exec:java@night '-Dexec.args=--cityName=Liverpool --days=1 --numAgents=300 --jobs=1 --stepDelayMs=0 --outputTag=lcr_winter_workplaces --exportHtmlDashboard=false --networkCircuityFactor=1.3 --SIMULATION_START_DATE=2026-11-02'
```

Key output: `outputs/PedSimCityNight/lcr_winter_workplaces/data/trips.csv`,
`edge_volume.csv`, and `outputs/lcr_winter_workplaces/trip_diagnostic.csv`.

## Limitations before using results as evidence

- Streetlight inventory and generic photometric assumptions do not verify
  whether a lamp is operational or its actual output/beam geometry. Building
  occlusion is approximate.
- The network's `Bc_Rd` currently uses degree as a *placeholder*, not weighted
  betweenness centrality; `district` and `gateway` are also placeholders.
  Source road access restrictions and crossings need further validation.
- No local travel survey / commute-mode calibration has been applied. Model
  diagnostics that quote ISTAT are Turin reference comparisons, **not**
  Liverpool validation. The six-authority 2021 census is older than the
  streetlight and road snapshots.
- The run is a functional test of loading, routing and export. For policy use,
  validate walks, workplaces, fixture properties and observed night flows,
  then do a sensitivity sweep over lamp assumptions and agent seeds.
