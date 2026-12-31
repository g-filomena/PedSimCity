# Changelog

Notable changes to PedSimCity, most recent first, dated by the day they landed. The format
follows [Keep a Changelog](https://keepachangelog.com).

**Version 2.0.0** is everything below, since 1.22 (February 2024). It is a major version because the
modules, the city data and what a seed gives have all changed: results of 1.x are not reproduced by
it. The code of the published studies is at the tags `plos-one-2020`, `ceus-2021` and `jenv-2022`.

## 2026-12-31

### Changed
- **The separate parts of what an agent knows are joined by the shortest ways between them**
  (`PartsJoin`): one search from all the parts at once, a minimum spanning tree. GeoMason-light's
  `Islands` joined two parts at a time, not always by the shortest way, and the result depended on the
  order of the streets. Agents with a map of their own can take other routes than before with the same
  seed; night agents, who have none, take the same.
- The city preparation installs walkscape 0.7 from PyPI, unless a checkout is beside this repository.
  `--sidewalk-policy centrelines` is gone with walkscape's own: a city saved with it is rebuilt with
  `sidewalks`, with a warning.
- The release publishes the Java package with the token GitHub gives to each workflow.

### Performance
- Two days of activity in Torino with 253 residents, city loading included: 63 s instead of 317-337 s.
  On a network from walkscape, whose sidewalks leave the main streets in 684 parts instead of 54, they
  take 59 s; before, the first morning was not over after 28 minutes.

## 2026-12-24

### Added
- `pipeline/activity/01_census_ons.py` and `employment_bres.py`: the census and the employment layer of any
  city of England and Wales, from the 2021 census and the Business Register and Employment Survey. For the
  Liverpool City Region the census gives the shipped values in all 1,003 zones; employment differs in 19
  of 200, 0.5% in total, because the survey has been revised since.
- The generic lamp adapter reads the power and height an inventory gives lamp by lamp (`power_w`,
  `height_m`) and leaves out the lamps far from the network.
- `pipeline/core/junctions.py`: the nodes of one junction, of which a network with sidewalks has several.
  The city preparation computes betweenness by junction, counts a building once per junction it is seen
  from, and gives every node the buildings seen from its junction. The nodes have a `junctionID`;
  `--junction-tolerance` sets how close they are (15 m).
- `streetClass` on the edges of a rebuilt city, from walkscape: for a sidewalk or a side road, the class of
  its street; a crossing keeps its own `highway`. The simulation reads
  it to tell the main roads, which every agent knows; without the column it reads `highway`, as before.
- `pipeline/cityimage/barriers.py` builds the park barriers from OSM, as cityImage 3.3.0 did: there they are
  deprecated, and gone from 4.0.
- `pipeline/tests`: tests of the rules for barriers, districts, junctions, lamps and the adapters of
  England and Wales.
- The tests of the learning module, which were not in the repository although the module is.

### Changed
- `pipeline/` is divided like the modules of the model: `core/`, `cityimage/`, `activity/` and `night/`.
  `00_city_preparation.py` and the launchers stay where they were; every other script has moved.
- The city preparation always keeps dead ends and never merges nodes, as in Torino, Melbourne and London.
  Merging within 15 m and dropping dead ends were the defaults: `--consolidate-network`,
  `--consolidate-tolerance` and `--remove-dead-ends` are gone, and a saved `yes` is ignored with a warning.
- In the city preparation the two banks of a river are one barrier, from one confluence to the next, and a
  street is along it when it is the first one from the water on its side, within 100 m
  (`--along-water-limit`), or the first road behind a path. It was any street within 200 m of the river's
  axis with no other street between. Only a rebuilt city changes.
- Stages and measures of the validation have names instead of codes (`M1`-`M4`, `A1`-`A5`, `B1`-`B4`), also in the
  labels of the night module's `rule.csv`, `summary.csv` and `table.tex`; no value changed.
- `analysis/validation/Torino/` keeps the scripts of the validation series at its root; the later readings are
  in `checks/`, the figures in `plots/` and the first comparison in `september/`. The scripts read the
  observed data where `analysis/validation/observed.py` says, outside this repository.

### Removed
- `sep_barr` from the edges of a rebuilt city: no module read it.
- `pipeline/active_frontages.py` and `verify_step3.py`, used by nothing, and
  `drop_duplicate_centrelines.py`, which made `Torino_sidewalks`: a network from walkscape has no centreline
  beside its sidewalks. The last commit that has them is `1677c38`.
- The scripts written for Liverpool and Busan alone, replaced by the general ones. The layers of the two
  cities are unchanged; `CITY_CASES_README.md` says how they were built.
- Observed data on people, which the model does not read: Muenster's survey (`Muenster/empiricalStudy/`),
  London's GPS tracks and the table of Barcelona's matched tracks. They are kept with the other observed
  data, outside this repository. What the model reads stays: `Muenster_clusters.csv` (means by group),
  `London_distances.csv` and `Melbourne_walkLengths.csv` (lengths of walks). `remap_track_nodes.py`
  takes the path of the track layer.
- The jars of `lib/`, which nothing reads: Maven resolves the dependencies. MASON stays, in `lib/sim/`.
- `vodafone_compare.py` of Torino's validation: `night_score.py` has its measures.
- Cuebiq from the night module's validation, scripts and scores: its filter kept phones that do not move. The
  Validation rule is still not met, on 14 of 18 checks instead of 18 of 24.

## 2026-12-23

### Added
- `pipeline/barriers.py`: the rivers, parks, railways and main roads along each street, assigned here
  instead of by cityImage, where those functions are deprecated. Parks, railways and main roads have the
  values of cityImage 3.3.0 on Muenster, Melbourne and Torino.
- `pipeline/dependencies.py`: checks that the environment has the cityImage and walkscape the city
  preparation needs, before a run.

### Changed
- The city preparation runs on cityImage 3.3 (below 4) and takes the pedestrian network, the streets
  and the isovists from [walkscape](https://github.com/g-filomena/walkscape). A network has the
  sidewalks, or the road where none are drawn: `--sidewalk-policy keep_both` is gone, and a saved
  `keep_both` becomes `sidewalks`. What else changes in a rebuilt city is in `pipeline/README.md`.
  **The shipped cities are not rebuilt**: they are those of cityImage 2.2.0.
- The published package has the code and not the city layers; clone the repository to run a city.
- `DISTANT_LANDMARKS` costs a segment its length times `1 - globalLandmarkness`, to the power of the new
  parameter `distantLandmarksStrength` (1; 0 gives the shortest route, a higher one longer detours to
  keep a landmark in sight). It cost
  `1 - globalLandmarkness` whatever the length, so where no landmark is in sight the route was the one
  with the fewest segments, and it depended on how the network is cut. On the same trips (seed 1,
  `perceptionErrorSD=0`; 1,000 in Muenster, 949 in Melbourne) the median route goes from 1.24 to 1.07
  times the shortest in Muenster and from 1.10 to 1.00 in Melbourne, the 90th percentile from 1.98 to
  1.57 and from 1.90 to 1.22. It still differs from `DISTANT_LANDMARKS_DISTANCE` on about half of the
  trips. No other model uses this search.

### Fixed
- `RemoteLauncher` could not compile the model on the server: it used the jars of `lib/`, which lack some the
  model needs. It compiles with Maven, and runs with the dependencies Maven resolves there. `server.maven` in
  `server.properties` and `--maven` say which Maven; `server.classpath` and `--remoteClasspath` are gone.
- A learner knew a region one update of its cognitive map late: the regions were read from the known
  network before it was rebuilt. The learning module only.
- The learning module's `streetVolumes` files had 0 for every street and agent type: passages were
  counted by agent type and hour, and read by agent type alone. The files of `routes` were right.
- A node the terrain raster has no value for stood at sea level in the sight lines, and one below sea
  level was raised to it. The first is now left out of the observers, the second keeps its elevation.
- The release workflow could not build: it did not fetch the MASON jar from Git LFS, and four Javadoc
  comments stopped the package.

### Removed
- `src/main/java/pedsim/learning/FUTURE_WORK.md`, an assessment of July 2026 of code since replaced.

## 2026-12-22

### Changed
- Every leg starts and ends at its own moment, not at a multiple of the step. An agent keeps the
  moment it left, arrived, ended a stay or got off a vehicle; stays and rides count from there, and
  the first move of a leg covers the time up to the next step. A leg used to wait for a step to
  start and lasted until the end of the step it ended in. `duration_min`, `start_step` and
  `end_step` in the trip files are exact, so durations are shorter than before by some minutes.
- The population is drawn with a generator for each resident, inbound flow, tourist and parking
  claim (`Populate.drawFor`). All came from one, so a street less that made one more or one fewer
  person look for a parking space gave the city other tourists. Tourists are
  added before the inbound commuters by car, and have lower IDs than they. **A seed gives another
  population than before.**
- Agents leave home at a moment of their own instead of in batches every 20 minutes. Every agent has
  a clock (`DepartureDraw`), an exponential draw run down at the rate the departure share and its
  persona's weight give it while it is at home; commuters leave at the minute already drawn for them.
  On its first step an agent walks for what is left of the step, and `trip_diagnostic.csv` has the
  minute it left. The day's departures now vary around the number asked for, as a Poisson count,
  where they were fixed. `releaseAgentsEveryMinutes` is 5 (it was 20) and only sets how often the
  demand is read. **A seed gives another run than before.**
- Who leaves no longer depends on a position in the list of who is at home, where one person more or
  less changed the departures of the whole city for the rest of the day.
- The light A/B experiment keeps releasing its pairs every 20 minutes (`NightPars.abReleaseEveryMinutes`).

## 2026-12-21

### Changed
- The city preparation's districts stage assigns the pedestrian nodes their districts and gateways
  with `pipeline/districts.py` (`districts_to_nodes_from_polygons`, `amend_nodes_membership`,
  `find_gateways`), copied from cityImage's master of 21 December 2026, instead of calling
  cityImage, where those functions are to be deprecated. The copies are today's cityImage code,
  newer than the PyPI release `build_city.bat` installs (3.1.0): ties are broken by geometry, not
  by the order of the rows (a node in or near several polygons takes the district most of them
  have, then the lowest; amending prefers the larger part, then the nearest neighbour), so a
  rebuilt city may have a few nodes in another district than before.

## 2026-12-18

### Fixed
- `PathFinder.routeSequence` looked for a sub-goal already passed among the junctions the walked
  streets are drawn from, so it missed some: the route went round to reach the sub-goal again, or
  back along a street it had just walked. It now looks among the junctions the walk reached. On
  1,000 origin-destination pairs of Torino with 1 to 3 sub-goals near the straight line, 4 routes
  by road distance and 1 by angular change were affected, one of them 3,019 m instead of 1,796 m.
- A leg that backtracked to the origin and found a direct street there took the street but routed
  the next leg from the origin again, which left a gap in the route.

### Changed
- `CognitiveMap.getAgentKnownBarriers` returns a read-only view. It copied the set of all barriers
  at every street a search looked at, for agents without an individualised map in every model but
  pure minimisation. Routes do not change.

## 2026-11-27

### Changed
- A/B twins share their random streams. `NightPopulate.populateABTest` gives both twins of a pair
  one seed for the generator their day is drawn from and one for a separate generator their route
  searches draw from (`NightAgent.shareRandomStreams`, `Agent.getRouteRandom`), so at equal weights
  they live the same day and with the weights on they part only where the weights make them. The
  non-vulnerable twin takes the vulnerable one's commute as car parks left it
  (`ActivityAgent.copyCommuteFrom`). Every other agent draws as before: its route generator is its
  own.

### Fixed
- A/B twins drew their agendas, stays and walk decisions apart, and a leg's destination was copied
  from the other twin only while the other's was set and not home, so at zero weights 41% of legs
  were matched on `Torino_sidewalks` (about a third on `Torino`). Now every leg matches at zero
  weights, and 88-99% with the weights on. Twin results before this date compare partly different
  days; Validation's twins and the 16 arms of 9-10 Nov were re-run (Turin protocol, 27 Nov).

## 2026-11-25

### Added
- `exportRoutes` (default true): `--exportRoutes=false` skips the daily routes GeoPackage, which is
  ~440 MB a day on `Torino_sidewalks` at 20% of residents.
- `DestinationIndex`: the nodes an agent can choose among, laid out per purpose as flat arrays and
  scanned by distance, in the order of the distance lookup it replaces.

### Changed
- Destination choice and the anchors of agents without a workplace read `DestinationIndex` instead
  of searching every node in reach and filtering it by attraction. Destinations are unchanged: a
  calibration run (`lhs_016_summer_wed`, `Torino_sidewalks`, 20%, one day, commit `e4187e6`) gives
  byte-identical `edge_volume.csv`, `trips.csv` and street volumes. It took 35 min with the
  GeoPackage export in one transaction (GeoMason-light 2.3.1-SNAPSHOT), 32 min without routes, and
  63 min before; the three ran at different loads of the same server.
- `WorkplaceChoice.draw` reads each attraction map once into arrays instead of walking the map, and
  divides by the distance when the decay is 1. The draw is unchanged: WorkplaceChoiceTest compares
  it with the definition, and the same calibration run is byte-identical again. It took 14 min,
  against 35-54 for Calibration's runs without it at the same hours on the same server.
- `night_calibrate.py`: the emulator's variance excludes its white noise, so the seed variance
  enters the implausibility once, as the variance between replicates within a season; the
  discrepancy of the centre ratio is 10% of the ratio rather than of its logarithm;
  `emulator_checks.csv` gains the standard deviations that entered.
- `night_sweep.py`: the autumn days are 29 October and 2 November 2025.
- `ActivityAgent.destinationCandidates` takes the radius and returns the choice set, already
  narrowed to the purpose's opportunities.

## 2026-11-24

### Added
- `cityimage_sweep.py design morris` takes `--parameters`, `--scenarios` and `--prefix`, so a
  Morris screen can cover a subset of the factors on a subset of the scenarios (Melbourne's sensitivity of the local landmarks);
  the factors left out stay at their defaults. Without them it builds the same design as before,
  checked against `design_A3.csv`. `morris` reports only the factors the design varies.

### Changed
- MASON resolves from `lib/`, a Maven repository (`sim:mason:21`, the coordinates GeoMason-light
  builds against), instead of a `system` dependency on `lib/mason-21.jar`. It is an ordinary compile
  dependency, so it is on every run's classpath without being listed per launcher, and it is in the
  jar-with-dependencies. The jar is now `lib/sim/mason/21/mason-21.jar`; the remote launcher's
  classpath follows (a `server.properties` that sets `server.classpath` needs `lib/sim/mason/21/*`).

## 2026-11-23

### Changed
- The pre-commit hook formats only the staged Java files (`spotless:apply -DspotlessFiles=...`).
  It formatted the whole tree, which left whitespace changes in files nobody was committing.
  pre-push and CI still check the whole tree.
- `dashboard.html` and `bg.png` moved from the repo root to `src/main/resources/web/`;
  `SimulationRestApi` serves them from the classpath and accepts only a bare file name
  (`dashboard.html`, or a `.png` / `.jpg`), so it no longer depends on the working directory.
- `pedsim.learning.routeMemorability` is `pedsim.learning.memorability`, the last camelCase
  package.
- The distant-landmarks search (`DijkstraGlobalLandmarks`) is length-neutral: a segment costs
  `1 - globalLandmarkness` of the node it leads to. It cost that divided by the segment's length,
  which made long segments cheap: on Melbourne (VISTA lengths) bare `DISTANT_LANDMARKS` routes
  were 2.1x the shortest path at the median, 5x at the 90th percentile and up to 90x. Changes
  bare `DISTANT_LANDMARKS` only; the `_DISTANCE` and `_ANGULAR` variants use another search.
  Measured before and after on 1,000 trips (seed 1, floor-area OD, `perceptionErrorSD=0`): median
  1.67x to 1.09x the shortest path, 90th percentile 4.1x to 2.0x, maximum 65x to 5.9x, and the
  other three scenarios of the run identical route for route.

## 2026-11-15

### Added
- cityImage: `routeLengths`, the layer of an observed distribution of walked route lengths
  (`<City>_<layer>.csv`, `metres,weight`). Each pair of the generic OD matrix draws its length
  from it and its destination among the nodes whose shortest-path distance from the origin is
  nearest that length.
- `Melbourne_walkLengths.csv`: VISTA 2022-25 weekday walking stages inside the City of
  Melbourne, 07:00-18:59 (2,308 stages, median 416 m), and `pipeline/vista_walk_lengths.py`,
  which builds it.
- `RouteChoicePars.barrierType`, `preferenceNaturalBarriers`, `aversionSeveringBarriers`,
  `naturalBarrierFactor` and `severingBarrierFactor`: the barrier perception of a model that
  navigates by barriers and states none of its own.

### Changed
- `BarrierPreferences.DEFAULT` is `BarrierPreferences.fromParameters()`, read when a model is
  built. Defaults unchanged (all barriers, 0.70 and 1.30).

## 2026-11-11

### Added
- `Agent.perceivedCostFactor(EdgeGraph, double)`: the factor an agent perceives a street's cost to
  be off by, the drawn perception error unless a module overrides it.
- `Agent.plansBeyondKnownNetwork()`: false; a module whose agents plan over the whole network while
  holding an individualised map overrides it.
- `ActivityAgent.destinationCandidates(...)`: the places an agent chooses among, all of those in
  reach unless a module overrides it.
- Learning: familiarity planning (`familiarityPlanning`, `uncertaintyPremium`,
  `unfamiliarErrorMultiple`). Learners and their shadows plan over the whole network; a street's
  cost grows with how unfamiliar it is (`CognitiveMap.familiarity`, 0 to 1), and its perception
  error is fixed for the leg and shared by learner and shadow.
- Learning: destinations among the places a learner knows of (`awareDestinations`,
  `awarenessThreshold`, `discoveryProbability`).
- Learning: `learningEnabled`, which leaves every learner with the map it started with.
- Learning: `snapshotDays` and `LearningSnapshots`, which write each learner's known streets, the
  opportunities it is aware of and the places it has chosen to `snapshots/`.
- Learning: a `knowledgeLevels` value above 1 is a radius in metres around the anchors.
- Learning day log: memory profiles, every learner every 15 days, where new knowledge lies relative
  to the anchors, and per pair the share of the route on main roads and its familiarity.

### Performance
- `CognitiveMap.isInKnownNetwork` no longer copies the known network on every call.
- Learning: the visibility cones of a route are computed in parallel, and the collage merges runs
  of cells repeated on consecutive rows into one rectangle.

## 2026-11-10

### Added
- Learning: memory profiles (`MemoryProfile`): integrators, non-integrators and imprecise
  navigators, sorted by spatial ability (`integratorShare`, `impreciseShare`), with
  `unintegratedKeep`, `unintegratedFade` and `impreciseRouteGain`.

## 2026-11-09

### Added
- `Agent.edgeCostFactor(EdgeGraph)`: a per-agent multiplier on the cost of a street, 1.0 unless a
  module overrides it.
- `CognitiveMap.knowsCityCentre()` and `copyKnowledgeFrom(...)`; `fuseBoneWithCommunityNetwork` is
  protected. `ActivityAgent.copyPersonFrom`; `ActivityPopulate.samplePersona` is protected.
- Learning: habit modes (`habitMode`), shadow pairs (`shadowPairs`, `knowledgeLevels`,
  `fixedPersona`) and `rebuildEveryDays`.

### Changed
- `CognitiveMap.getWayfindingEasinessThreshold(from, to, regionBased)` takes the two ends of the
  space it judges.
- Learning: vividness is a function of the grid and the two places; the grid fades as one scale
  factor; the known space is the cells above `memoryThreshold` (0.5 walks), which replaces
  `memoryPercentile`; each walk leaves a floor (`consolidatedShare`, 0.32); route meaningfulness is
  back in a bounded form (`meaningfulnessGain`).
- Learning logs one line a day: known networks, recognition thresholds, route efficiency, and with
  shadow pairs one line per knowledge level.

### Fixed
- The non-vulnerable A/B twin had no persona, sex, speed or commute mode matching its twin's; it
  copies them now, and the commute mode of the vulnerable twin is drawn once.
- The A/B twin mode crashed after the car parks arrived (20 Oct): `NightPopulate` hid the inherited
  `state`.
- The A/B twin mode released one pair per dark event; it releases `ceil(abTestPairs / dark events)`
  per event, so `abTestPairs` is honoured.
- Learning: a collage threshold of 0 on an empty grid selected every cell, and growing the grid
  shifted remembered cells.

### Removed
- `LearningPars.cognitiveMapRebuildFraction`.

## 2026-11-08

### Added
- `RouteChoiceActivation`, `Heuristics.setActivation` and `Agent.configureHeuristics`: an agent
  with route-choice probabilities of its own samples its model per trip from them. Learning agents
  take the survey's population row; core, activity and night agents are unchanged.
- `RouteTrace.mechanismSummary`: the day's summary line counts legs by route-choice mechanism.
- `CognitiveMap.getLocalLandmarkThreshold(origin, destination)`, read by `LandmarkNavigation`.

### Changed
- Spatial ability follows the Santa Barbara Sense-of-Direction scale (normal, mean 3.83, SD 1.06 on
  1-7, rescaled to [0, 1]); it was uniform on 0.5-1.0. Random streams are unchanged.
- `CognitiveMap.getAnchors()` keeps the anchors of the activity bone, home first.

### Removed
- `StringEnum.RouteMeaningfulnessFactor` and the old route-meaningfulness code;
  `Heuristics.setActivationProbabilities` and `getLocalLandmarksThreshold`.

## 2026-10-21

### Added
- **Overnight tourists.** A night's tourists are the month's presences over its days
  (`ActivityPars.touristNightsByMonth`), built as `Persona.TOURIST` agents after the residents so
  the residents' draws are unchanged. Each sleeps at a node drawn in proportion to its beds
  (`<City>_accommodation.csv`) and follows a `TouristDay`: out among the sights until late
  afternoon, lunch at the first stop after the lunch hour, back to the accommodation, out again for
  dinner, then a bar or a show for `touristNightlifeShare` of them. A tourist does not revisit a
  sight, looks for sights within `touristChoiceSetRadiusMetres` (8 km), and goes by public
  transport when stops serve both ends of a leg it does not walk, otherwise by taxi; it has no car.
  Tourists are outside the residents' leg budget, statistics and discretionary release
  (`ActivityAgent.isResident`). The day summary counts taxi legs.
- **`ActivityPurpose.SIGHTSEEING`**, from the `tourism` values attraction, museum, gallery,
  viewpoint, zoo and theme_park. Its attraction is yearly visitors per sight when the city has
  `<City>_sights.csv`, the tag count otherwise.
- **`engine.Tourists`** reads `<City>_accommodation.csv` and `<City>_sights.csv`; a city without
  them, or without `touristNightsByMonth`, has no tourists.
- **Lunch at home.** A worker goes home for lunch with probability `lunchHomeShareWorker`, by the
  commute's mode, when a break of `lunchHomeBreakMinMinutes` to `lunchHomeBreakMaxMinutes` (60-90
  min) leaves at least `lunchStayMinMinutes` at home after the journey there and back; otherwise
  it eats at work. Inbound commuters do not. The day summary counts lunches out, at home, and at
  work for want of time.
- `pipeline/accommodation.py` (generic) and `accommodation_torino.py` (the Regione Piemonte
  register, 2020), `pipeline/sights.py` and `inputData/Torino/sights/visitors.csv` (Osservatorio
  Culturale del Piemonte 2023). Turin: 23,581 beds on 245 nodes, 111 sights on 97 nodes.

### Changed
- **Turin's lunch shares are for employed people**: 14% out (restaurant and bar), 50% at home,
  from ISTAT's figures for the employed in Italy scaled to Piedmont (derivation in
  `Torino.properties`). They were the figures for everyone aged 3 and over, divided by the
  employed share.
- Turin's tourist nights: Osservatorio Turistico della Regione Piemonte, 3.86 million presences in
  the city in 2022, in the monthly profile of 2023.

## 2026-10-20

### Added
- **Public transport legs.** A commute or leg that is not walked goes by bus, tram or metro with
  probability `transitShareWorker` / `Student` / `Discretionary` (Turin: ISTAT 2011 commutes inside
  the city). The agent walks to a stop within `transitAccessRadiusMetres` (500 m) of its origin,
  drawn by departures, is away for half the headway plus the ride at `transitSpeedKmh`, and walks
  from a stop near its destination; after an outing by transit it goes home by transit when stops
  serve both ends. Stops and their weekday departures are `<City>_transit_stops.csv`, written by
  `scripts/build_transit_layer.py` from any GTFS feed.
- **Car legs into a restricted zone.** Of what is neither walked nor by transit,
  `carShareWorker` / `Student` / `Discretionary` is driven. A car driven to a destination in the
  zone (`<City>_restricted_zone_nodes.csv`) is left in a parking structure within
  `carParkRadiusMetres` and the rest walked; elsewhere it is left at the door. Commuters take a
  space for the day within the structures' capacity at the run's scale (`CarParks.reserve`); one
  who finds none goes by transit or puts no one on the street. A shorter visit needs a space left
  free.
- **Inbound commuters**: everyone who lives outside the city and works or studies in it
  (`<City>_inbound_commuters.csv`, 179,715 people in Turin from the ISTAT 2011 matrix), built as
  agents when their journey reaches the street: by train at a station the trains from their origin
  call at (`<City>_rail_reach.csv`, the one nearest the job), by tram, metro or bus at a stop near
  the job, by car at a car park when the job is in the restricted zone. Their departure and
  journey times come from the matrix's bands. They are outside the residents' budget and
  statistics.
- **A lunch break from work**: `lunchOutShareWorker` of workers go to a dining destination near
  the workplace between `lunchEarliestMinute` and `lunchLatestMinute` (12:00-13:30), for 20-40
  minutes (Nomisma for Cirfood).
- `AgentStatus.AWAY` and the core seams `travelUnwalked`, `walksBack`, `returnFromAway` and
  `legRole`: a module can send an agent off the street for a ride and resume it.
- A `leg` column in `trip_diagnostic.csv`: `walk`, `to_stop`, `from_stop`, `to_car` or
  `from_car`.
- `pedsim.activity.mobility`: `ModeChoice`, `CommuteMode`, `Ride`, `TransitStops`, `CarParks`.
- Pipeline: `inbound_commuters_istat.py`, `rail_reach.py` (any rail GTFS; also writes
  `<City>_rail_stations.csv`), `parking.py` (generic) and `parking_5t_torino.py`.

### Changed
- `scripts/build_transit_layer.py` reads a GTFS folder or zip (`--gtfs`), the extended route types,
  and counts each stop's departures on a weekday (`--date`).

## 2026-10-19

### Added
- **`Torino_sidewalks`**, Torino without the road centrelines whose sidewalks are drawn along both
  sides (`pipeline/drop_duplicate_centrelines.py`): 1,558 centrelines (60.7 km) removed, 41,893 to
  39,265 edges, surviving IDs kept.
- `--sidewalk-policy` in the city pipeline, saved in `prep_config.json`.

## 2026-10-18

### Added
- **WORK attraction is employees** when the city has `<City>_employment.gpkg`
  (`pipeline/employment_istat.py`: ISTAT 2011 industry census, 404,164 employees in Turin), split
  evenly over the nodes each census section claims. Within 1 km of Piazza Castello it holds 14.6%
  of Turin's jobs, against 2.3% from building footprints; the walked worker commute share is 16.8%
  (ISTAT 16.3%).
- `pipeline/street_corridors.py` writes `<City>_streets.csv`, the street each edge belongs to
  (a corso with its side roads and sidewalks, a pedestrian street with its arcades).

### Changed
- **Destination candidates are the nodes that hold something for the purpose** (all nodes only
  where none does), and the size term is `ln(attraction)`. With `ln(1 + attraction)` over every
  node in reach, 67-96% of discretionary legs ended at a node without the purpose.
- **An edge's hourly volume counts the hour it was entered**, not the hour the trip ended.

## 2026-10-16

### Changed
- **After dark, the cost of the route decides whether a leg is walked at all.** The walk-share
  curve is read at the leg's length times what its night route costs per metre
  (`NightRouteCost.perceivedLengthRatio`, through a new `ActivityAgent.perceivedLegMetres` seam),
  so a leg through dark, enclosed or empty streets is walked as rarely as a longer one, and more
  rarely by vulnerable agents. Fewer people walk after dark than in daylight at the same clock time
  (Uttley and Fotios 2017); the night weights now act on that as well as on the route.
- **Each night agent draws its own reassurance level**, uniformly between `minReassuranceLux` and
  `maxReassuranceLux` (8.9 and 26 lx, the plateau range of Portnov, Fotios et al. 2024), and it
  sets the darkness in the route cost, the expected darkness of unknown streets and the hurry rule.
  The class expectation is exact at any level (running sums over each class's streets sorted by
  illuminance). A/B twins share their level.

### Fixed
- **A night agent's first leg out of home crosses the mode choice.** `NightAgent.planTrip`
  restated `Agent.planTrip` without `walksLeg`, so every outbound leg was walked however long it
  was, and only chained legs were offered another mode; the override is gone. On a summer day at
  20% of Turin's residents the night module now plans about half the metres it did (85,600
  against 163,000 km on the first day of one run), in line with the activity tier. Night results before this date
  over-count long walked legs.

### Removed
- `NightPars.reassuranceLux`, `minVulnerableLightSensitivity`, `maxVulnerableLightSensitivity`,
  `nonVulnerableLightSensitivity` and `NightAgent.lightSensitivityThreshold`: the drawn threshold
  only decided where an agent walked faster, while the cost used a fixed 10 lx for everyone.

## 2026-10-08

### Added
- **Enclosure and empty streets in the night route cost.** A street costs more after dark the
  smaller its smallest isovist (`Enclosure`, 0 at `enclosedAreaM2` = 5,000 m2 and above; Fisher and
  Nasar 1992) and the fewer open venues along it (`EyesOnStreet`, saturating at
  `eyesSaturationPer100m`; Jacobs 1961, Ferraro 1995), each by a weight per vulnerability
  (`enclosureWeight*`, `emptyStreetWeight*`, 1.0 and 0.5, unsourced).
- `pipeline/street_isovists.py` writes `<City>_street_isovists.csv` from cityImage's
  `street_isovists`.

### Removed
- `scripts/publish_site.py`, `publish_site.bat` and `scripts/site/`: the results site is built and
  deployed from `../inclusivestreets/`.

## 2026-10-05

### Changed
- **A night agent expects an unknown street to be as dark as its class is on average.** It used
  the darkness of the class's median illuminance, which is 0 for every major class in Turin (median
  15-20 lx) although a quarter of residential and footway length is under 10 lx: 88% of the dim
  length was believed lit by anyone who did not know it, so planning ignored darkness off the known
  network and the darkness weights had almost nothing to act on. The expectation is the
  length-weighted mean darkness of the class (`NightLighting.expectedDarkness`); the re-plan on
  surprise compares it with the darkness seen.
- **Angular routing searches the primal graph; the dual graph is gone.** A search state is a
  street walked in one direction, and a turn costs the deflection between the two streets' chords
  at the junction (`Deflection`) - the same angle cityImage writes as `deg`, to under 1e-6 degrees
  on every bundled city. The route is the least cumulative deflection over every street leaving
  the origin and every street reaching the destination, ties going to the shorter. The dual
  search fixed the best-aligned street at each end and kept the first pair that connected, then
  inferred the junctions it had crossed and trimmed the path; on 500 Melbourne OD pairs the new
  route is never more angular (254 less, 246 equal, of which 196 shorter), mean 393 -> 368 degrees.
  Street volumes from the two correlate at Spearman 0.63: on a grid, many routes tie on angle, so
  angular volumes depend on how ties are broken.
  Routing time on the same 2,000 Melbourne pairs: 3.4 ms per angular route against the dual
  search's 4.3 ms (road distance, the control, 1.0 ms either way).
- **A leg towards a sub-goal pays the turn out of the street it arrived by**, so a route through
  gateways or landmarks minimises the deflection actually walked; the dual search started each leg
  free. Backtracking in an angular sequence routes angularly.
- **Visible side streets are added to a known network explicitly.** Every street leaving a
  junction of a known street is known; this was done before through the known dual network. The
  day summary reports how much it widens known networks.
- Angular routing is available on every city: no `_edgesDual` / `_nodesDual` layer is read.
- The day summary's angular line loses its dual-specific counts (no dual path, trimmed away,
  unknown dual endpoint).

### Removed
- The dual graph and everything built on it: `PedSimCity.dualNetwork`, the known dual network and
  its islands per agent, region dual subgraphs, `dualGraphLoaded` and the angular gates on it,
  `PathFinder`'s dual backtracking, candidate centroids and path cleaning.

### Changed
- **A parameter the running module does not declare stops the run**, naming it and the closest
  declared name; it used to be ignored, so a misspelt or removed parameter ran the default.
  `LearningPars.halfLifeMemoryForRoutes` is `halfLife`, its command-line name.
- **Each city's layers carry a provenance file**, `resources/<City>/<City>_provenance.json`: the
  pipeline's command, settings, code commits and package versions, inputs and outputs with sha256,
  and a record per stage of when and with what it was computed (a reused checkpoint keeps the record
  of the run that made it). The lighting chain adds its own section; `pipeline/provenance.py
  --from-log` reconstructs the stages of an earlier run from its log.
- **London's official buildings** leave out archways, footbridges and bridges, and take the heights
  OS does not supply from the EA LiDAR first-return DSM (`height_source`); the pipeline's
  `--min-building-area` keeps smaller buildings as occluders only.
- **A city's network options are saved in `prep_config.json`** (consolidation and its tolerance,
  dead-end removal, the clip buffer) and reused by any later run that does not give them; the
  launchers no longer turn a blank answer into "consolidate". A Torino rebuild on 5 Oct ran with the
  default consolidation and halved the network before it was caught.

### Fixed
- `scripts/run_night_comparison.bat` defaulted its baseline arm to the removed
  `--maxKnownDarkEdgeCostMultiplier`, so the baseline ran the model defaults; it sets both
  darkness weights to 0, as `run_day_night_comparison.py` does.
- `Paris_edgesDual.gpkg` declared `u` and `v` as text; they are integers, as in every other city.

## 2026-10-02

### Changed
- **Districts are angular.** The districts stage asked cityImage for `weight="rad"` on a drive dual
  graph that carried only `deg`, so python-louvain weighted every link 1 and every partition the
  pipeline built since 13 July was topological. cityImage 2.2.0 writes the deflection in both units
  and refuses a weight no edge carries. Melbourne goes from 39 districts to 54, gateways from 1,234
  to 1,627. Region navigation on any pipeline-built city ran on topological districts until the
  city is rebuilt (`bug_changelog.md`).
- **The network is cleaned again after node consolidation.** Consolidating junctions leaves
  pseudo-nodes, dead ends and near-copies of a street (a street and its sidewalk merged at both
  ends); a second `clean_network` with the same options removes them (Melbourne: 6,524 -> 6,384
  nodes, parallel edges 3,716 -> 2,475, in 6 s).
- **Sight-line targets start at 3 m again**: the stage passes `min_target_height=3.0`, since
  cityImage 2.2.0 applies its own 5 m default to whatever it is given.
- **Re-running a stage invalidates what depends on it.** A stage that writes new checkpoints
  removes those of the stages downstream of it (and the shipped sight lines), with a warning naming
  the stages to re-run, so `finalize` can no longer ship one network's edges with another's nodes.
- The consolidation's `old_nodeID` list no longer reaches `<City>_nodes.gpkg`.

### Added
- `GraphLayersContractTest` (slow): every bundled city's graph layers, loaded the way
  `Import.readGraphs` loads them, build the graphs they describe in GeoMason-light - one node per
  junction carrying its id, one edge per segment joining its `u` and `v`, a dual node for every
  primal segment. It fails on the first 2.2.0 Melbourne build, whose dual graph lost 925 segments to
  merged centroids (fixed in cityImage's node consolidation), and passes on all five bundled cities.

## 2026-09-28

### Changed
- **The sight-line stage leaves chunk cleanup to cityImage.** `compute_3d_sight_lines` writes its
  per-chunk GeoPackages to a temporary subfolder of the working directory and removes it itself,
  so the pipeline's own removal of `./sight_lines_tmp` is gone. Its progress is logged, one line
  each time the bar advances.

## 2026-09-27

### Changed
- **Parallel streets are routed as separate streets.** cityImage now keeps two streets between the
  same pair of junctions (a crescent beside a road) as parallel edges instead of splitting one at a
  midpoint node, and GeoMason-light 2.3.0 stores every edge per node pair (`getEdgesBetween`;
  `getEdgeBetween` answers the shortest). Routes are rebuilt from the edge the search took, not
  looked up by node pair (`Dijkstra.retrieveFromPrimalParentGraph`, `PathFinder.checkEdgesSequence`),
  so a route no longer switches to the parallel street it did not choose. `NetworkBuilder` adds every
  parallel street to an agent's known network, and `DijkstraAngularChange` resolves junctions with
  the arrival-aware `getPrimalJunction`. Requires GeoMason-light 2.3.0 and a network rebuilt with
  the cityImage release that carries the new cleaning; today's gpkgs still hold midpoint nodes.
- **Gateways: one per exit-entry pair**, on the shortest street between them, where parallel streets
  used to make one each. `entryAngle` is the bearing from the exit to the street's halfway point, so
  it follows a crescent's shape; it was the bearing from exit to entry.
- **The angular search never steps between two parallel streets.** They share one dual link, and
  taking it is a U-turn: to the far end of one street and back along the other, priced at whichever
  shared junction the dual graph stored. From the origin centroid, which has no arrival junction,
  the search could also record the wrong end, and `cleanDualPath` then dropped the wrong first edge.
  Starting on either street is still possible, since every centroid at the origin is a candidate.
  With no parallel pair in a dual path, the two-argument `getPrimalJunction` in `cleanDualPath` and
  `Landmarkness` is exact.

### Added
- `cityimage_sweep.py` scores Kendall's tau-b (tie-aware, numpy only) and coverage (the share of
  counters the model reaches) beside Spearman, overall and per spatial block; `--metric all_kendall`
  runs Morris on it. At 4,000 trips region and angular leave ~14 of 99 counters at zero, all tied.

## 2026-09-26

### Changed
- **Night routing is one priced cost, planned on beliefs and re-planned on surprise.**
  `NightRouteCost` prices a street at `length × (1 + darknessWeight × darkness(lux)) ×
  (1 + parkWaterWeight)`, the park term on park or waterside streets only, both weights by
  vulnerability. `darkness(lux)` falls concavely from 1 at 0 lx to 0 at `reassuranceLux` (10 lx),
  where pedestrian reassurance plateaus. The agent plans with measured lux on streets it knows or has
  seen this trip and its OSM class's median lux elsewhere; on a street darker than it believed, it
  re-plans to its destination and takes the new route only if it is cheaper than finishing the old
  one. A busy street (20th percentile of occupied streets) costs no darkness. It replaces the bypass
  reroute, which had no notion of cost: on a winter Torino day at 3,386 agents, 0.75% of legs ran
  over 8 km (longest 14 km for 5 km of straight line), one Dora bridge carried 1.9% of every leg,
  and agents walked 10.6% more than they planned. The same day now: no leg over 8 km, the bridge at
  0.47%, walked within 1% of planned, same wall time. **Every night lighting result before this
  date is superseded**, including the seasonal runs and the results site built from them.
- Removed with it: `NightBehaviour`, the bypass, `maxReroutesPerLeg`,
  `maxRerouteProbabilityInDarkness`, `maxKnownDarkEdgeCostMultiplier`, `lightSensitivityQuantumLux`,
  `NightLighting.darknessDepth` and the planner's two-attempt forbidden-set search.
  `ParameterManager` ignores unknown keys, so a script still passing one runs the defaults.
- `run_day_night_comparison.py`'s baseline sets both darkness weights to 0: routes that ignore
  light.
- **Melbourne's layers are rebuilt for the sensor validation**: City of Melbourne 2023 footprints
  only, with `height` corrected from roof elevation above sea level to height above ground; study
  area the council boundary less 200 m, network clipped 100 m inside it; no node merging; dead ends
  kept. It now carries the dual graph, barriers and landmark scores the shipped set lacked.
- GeoMason-light 2.2.3, which refuses a GeoPackage holding more than one feature table instead of
  reading them into one layer. The pipeline deletes each output before writing it.
- `pipeline/00_city_preparation.py` retries Overpass downloads and gains `--remove-dead-ends`.

### Added
- `--weightODByFloorArea` draws the cityImage OD matrix in proportion to the floor area attached
  to each node, and `--outputTag` writes a run's exports to their own folder so a sweep's concurrent
  runs do not overwrite each other.
- Enum-array parameters take a comma-separated list (`--scenarios=ROAD_DISTANCE,REGION_DISTANCE`),
  and the cityImage module gives each scenario one agent.
- `analysis/validation/Melbourne/cityimage_sweep.py`: spatial blocks, convergence / elements /
  Morris designs, runs and scoring of cityImage scenarios against the Melbourne counters. Like the
  rest of `analysis/validation/`, it is kept outside git.

### Fixed
- **The `barriers` stage tests park membership against whole park outlines.** It clipped barriers
  to the network's envelope first, and a ring cut open polygonises to nothing, so every street
  inside a park crossing the envelope was left unflagged — three parks on Torino, one on Melbourne.

## 2026-09-25

### Fixed
- **`min_lux` is joined onto graph edges, so the dark-spot half of the lighting gate can fire.**
  `NightLighting.isLit` has always tested it, but `NightEnvironment.joinIlluminatedEdges` attached
  only `mean_lux`, and the test passes when the attribute is absent — the degradation a city with
  no lighting pipeline needs. Every edge took that pass, so the gate was `mean_lux` alone and a
  street bright at both ends with a black middle read as lit. The join now carries both, counts
  them separately, and warns when `mean_lux` lands without `min_lux`. On Torino 8,671 of 44,278
  edges (19.6%) hold a sub-5-lux gap and 1,118 (2.5%) flip from lit to unlit at a 15-lux threshold.
  Reported as C1 by Marcin Wozniak's audit of the lighting pipeline and night layer.
- **A run no longer grows its heap with every simulated day.** `FlowHandler.routesData` was
  appended to on every leg and never cleared, so every route of the run stayed in memory and each
  day's GeoPackage re-exported all earlier days — per job, 374 MB on day 1 rising to 1,971 MB on
  day 5. It is cleared once the day holding it has been written. `TripRouteRecorder` held the same
  geometry a second time in `TripRecord.pathCoords`; the walked length is now measured once at
  capture into `distanceMetres`, and the coordinates are kept only when the HTML dashboard will
  draw them. Removes two duplicated length helpers with it. Four 20% Torino seasonal runs had died
  of `OutOfMemoryError` on day 4–5 of 5.

### Changed
- `aggregate_season_volumes.py --max-day` cuts a run back to the days its siblings also reached.
  Seasons are compared on absolute traversals, so a run that got further would otherwise read as
  busier.
- `publish_site.py` names the Pages branch explicitly (default `main`). Left to itself wrangler
  takes the current git branch, and a feature branch deploys to a preview URL — succeeding, printing
  a link, and leaving the live domain untouched. It also merges `trips_summary.json` with
  `setdefault`, so a trips file covering fewer jobs or days cannot overwrite a day-summary total.

## 2026-09-20

### Added
- **Mode choice per trip.** `Agent.walksLeg(origin, destination)` is asked once a destination is
  known and before any route exists: core walks everything, `ActivityAgent` draws against a
  walk-share curve at the distance the leg turned out to be. Both trip paths cross it, `planTrip`
  and `startChainedTrip`, so a chained leg is no longer walked whatever its length. A leg that is
  not walked produces no pedestrian metres and the agent never sets off; the commute is exempt,
  its mode having been settled by `decideCommuteMode` against the ISTAT curve.
- `ActivityPars.walkShareHalfDistance` / `walkShareSteepness` restored as the general curve, behind
  `TravelDemand.walkProbability` — an interface method that until now had no caller.
- `DaySummary` reports the realised walking share whole, by distance band and by ring out from the
  city centre, each with its count and the ring's mean leg length, plus a `discretionary_walk_share`
  column. The walking share is now something the model produces and is checked on.

### Changed
- **The trip budget counts every mode.** `ActivityPars.tripsPerPersonPerDay = 2.04` replaces
  `walkedTripsPerPersonPerDay = 0.51` — the same ISFORT figure without the walking share divided
  into it. Commute legs are charged to it whatever mode they are made by (`ActivityAgent.commutesOn`),
  since subtracting only the walked ones spent a driver's commute a second time as somebody else's
  discretionary walk.
- `walkShareHalfDistance` set to 1,500 m rather than the English NTS fit's 2,290 m. Interim: the
  level moves with it, but no half-distance fixes the level while the NTS *slope* stays shallower
  than the ISTAT-fitted Italian ones.

### Measured
- One Torino day, 3,386 agents: 65.8% of discretionary trips walked at 2,290 m, falling with
  distance as fitted (87.8% under 500 m, 43.9% between 2 and 5 km). **The periphery gradient does
  not follow**: mean leg length is 1,266 m in the centre, 1,484 m mid and 1,375 m in the outer ring,
  so peripheral agents are not offered longer trips and a distance-based mode choice has nothing to
  bite on. The cause is `ActivityPars.choiceSetRadiusMetres = 3000`, which makes the trip a
  peripheral resident would really drive unrepresentable — structurally the 2,700 m commute cap
  again. Layer 3, not another mode parameter, is where the periphery is decided.
- Audimob excludes walking trips under five minutes from its trip universe, so both figures the
  model takes from ISFORT — 2.04 trips per resident and the 20.6% walking share — omit exactly the
  trips a pedestrian model produces most of. Comparisons have to drop sub-420 m legs on both sides;
  see `references/README.md`.

## 2026-09-19

### Added
- Seasonal results page, published per city as `<City>/seasons`: metres walked per street, the
  split between vulnerable and non-vulnerable pedestrians, an hour scrubber and an hour player
  (`scripts/site/seasons.html`).
- `scripts/publish_site.py` stages `outputs/site_data/<City>/` beside the result pages and writes
  the index the page reads first (`data/seasons/summary.json`).
- `scripts/export_network_geojson.py` carries each edge's `length`, so the map can show metres
  walked rather than edges entered.

### Changed
- **An agent has a sex, drawn from the census in layer 1.** `female_pct` — women aged 15+ over the
  zone's adults — replaces `vulnerability_pct` on the census layer, and `ActivityPopulate` draws
  each agent's sex from its home zone alongside the persona. *Vulnerable* is then the night
  module's judgement about that fact, made in `NightPopulate.assignVulnerabilityStatus` and nowhere
  else: this module's vulnerable group is women. The census says who someone is; a model says what
  it makes of that.

  It replaces a set that was all females, males under 15 and males 65+, taken over every resident:
  68.9% of Turin against 52.5% now. The denominator was the deeper error — persona shares are drawn
  on the 15+ base, so no agent can be a child, while 11.7% of Turin's residents are.

  The realised share is logged at startup against the census expectation
  (`women: 52.3% of agents (census 52.5%)`), as the walked-commute shares already were.
- The results site and the `inclusivestreets.org` umbrella are two Cloudflare Pages projects, since
  one project serves the same deployment on every domain attached to it. `--project` defaults to
  `pedsimcity`, and `$WRANGLER` locates wrangler when it is not on `PATH`.
- Planning notes (`TODO.md`, the per-module `TODO.md` files, `bug_changelog.md`) are no longer
  tracked; they are working notes rather than user documentation.

### Fixed
- **A per-zone rate reached an agent through the node it was standing on, not the zone it was drawn
  from.** `NightEnvironment.deriveVulnerability` broadcast each zone's rate to every node within
  50 m and merged with `Double::max`; Turin's census sections are city blocks, so a node was claimed
  by a median of 5 zones and took the highest of their rates. The realised vulnerable share was
  74.1% against a census 68.9%. Sex is now read from the home zone the agent was actually sampled
  from, like the persona shares, and the node broadcast is gone — along with
  `PedSimCityNight.nodesVulnerabilityWeight`.

  The four seasonal Torino runs of 19 September were stopped part-way and relaunched on the
  corrected construct; every night figure computed before it overstates the vulnerable share.

## 2026-09-17

### Fixed
- Night reroute could send a vulnerable agent back along the route it had already walked:
  `NightAgentMovement.computeAlternativeRoute` did not advance `originalRouteIndex` when it applied
  a bypass, and the earliest-reachable-re-entry rule then preferred positions behind the agent.
  3.9% of trips had been carrying about 60% of all walked metres; walked distance now sits about
  1.4% above planned.
- The final edge of a route could never be bypassed, because the candidate loop read each remaining
  edge's *from*-node. The destination is now a re-entry candidate.

### Added
- `NightPars.maxReroutesPerLeg` (10) bounds applied bypasses per leg.
- `RouteTrace` reports a revisit factor — edge traversals against distinct edges — with the day's
  worst single leg beside it.

### Changed
- GeoMason-light 2.2.2, for the `Astar` predicate and multi-target search the night reroute needs.

### Performance
- One December night day at 423 agents: 571.9 s → 47.1 s, with identical output across the library
  step. The park-and-water edge union is held rather than rebuilt per edge relaxation; unlit-edge
  sets are cached per light-sensitivity threshold, quantised by
  `NightPars.lightSensitivityQuantumLux`; A* takes a predicate instead of a materialised avoid-set;
  and candidate re-entry points are narrowed rather than searched one at a time.

## 2026-09-16

### Added
- Darkness reaches route planning: `DijkstraRoadDistanceNight.lightingCostMultiplier` scales a
  **known** edge's cost from 1.0 at the agent's own sensitivity threshold toward
  `NightPars.maxKnownDarkEdgeCostMultiplier` (1.5) at total darkness. Unknown edges are left to the
  situated gate. 1.0 restores the previous behaviour and is the control.
- `NightLighting.darknessDepth` is the single measurement behind both the planning cost and the
  situated reroute-or-speed-up probability.

### Changed
- The vulnerable avoid-set is what is neither lit nor familiar, rather than whatever the agent does
  not know. This is the A/B experiment's manipulated arm.
- A/B twin pairs are released only into dark events; `NightTravelDemand` counts the date's dark-event
  capacity and warns when the experiment is larger than its own night.
- `routing/pathfinder` and `routing/pathfinding` became `routing/routers` and `routing/search`, each
  with a `package-info.java`. Class names are unchanged.
- `core.cognition.cityimage` became `core.cognition.elements`.
- Lighting pipeline: `FALLOFF_LAW = "isotropic"`, chosen by running all three laws over the same
  44,278 edges, and the uncited utilisation factor replaced by the downward light output ratio
  (mean 0.898 against 0.470). The two changes nearly cancel on `mean_lux`. Step 3 is vectorised, so
  a full Torino run takes about ten minutes rather than half an hour; Torino's lighting layer was
  rebuilt. The other five cities were not.
- All logging goes through `LoggerUtil`; the 24 `System.out` / `System.err` calls are gone.
- `scripts/build_transit_layer.py`, `scripts/run_day_night_comparison.py` and `scripts/dashboard.py`
  take the city from the caller instead of a constant.

### Fixed
- `DijkstraRoadDistanceNight` drew its own hard-coded 0.10 perception sigma, so `--perceptionErrorSD=0`
  did not pin the night router. It calls `costPerceptionError` now.
- `Torino_directional_lighting_lookup.csv` had been generated against `Torino_simplified` — 29,062
  rows where the full graph needs 88,556 — so most edge entrances fell back to the OSM `lit` tag and
  the rest matched by node-ID collision between two graphs. Regenerated.
- `DijkstraRoadDistanceNight` now applies the three relaxation skips its parent applies, and the
  known-network sets load through `initialiseKnownNetwork()` on both entry paths; an individualised
  agent on the three-argument path would otherwise have been returned no route at all.
- `run_day_night_comparison.py` compared a run with itself: all three flags distinguishing its arms
  were unknown keys, which `ParameterManager` drops silently. The arms are explicit arguments now,
  and identical arms are refused.
- `build_transit_layer.py` hard-coded EPSG:3003 and read its layer name off the filename.

### Removed
- `pedsim.transit` and the per-leg mode split that consumed it. Neither was wired into mode choice,
  and the walking legs around a stop — the part that would matter — did not exist.
- The `Torino_simplified` city.

## 2026-09-15

### Added
- A test suite: 74 fast tests under `mvn test` (about a second), plus `-Pslow-tests` for the three
  that need a real city. They pin what a simulation cannot check about itself.
- `RouteChoicePars.perceptionErrorSD` replaces a hard-coded 0.10, so `--perceptionErrorSD=0` pins
  the cost multiplier for a model comparison without a source edit.
- `-Dpedsim.trace=<file>` writes one line per planned leg, with no timestamps, so two runs are
  byte-comparable between machines.
- `CityLocation` measures the city's position from the street network's minimum bounding circle and
  the CRS the node layer declares; `ActivityPars.timeZoneId` states the time zone, which geometry
  cannot supply.

### Changed
- Route choice is a value. `RouteChoiceModel` is an immutable record of what an agent's route choice
  *is*; `AgentProperties` is the working copy one trip is planned against. `Heuristics` returns a
  model rather than overwriting one that cityImage or empirical assigned.
- Parameters have a declared precedence: module defaults → city file → command line → derived. The
  three passes that existed only to undo an earlier stage are gone.
- Sunrise and sunset are computed in clock time — longitude against the standard meridian, the
  equation of time, and the conventional −0.833° altitude. Turin's sunset had been 19:43 against a
  real 21:18 CEST.
- One definition of darkness, `Daylight.isDark(time)`. The fixed 20:00–06:00 window and
  `ActivityPars.useSeasonalDaylight` are removed.
- The HTML dashboard moved to the night module; `Pars.isNight` is removed.
- Core no longer has a word for darkness, lighting or vulnerability: each moved to the module that
  owns it, behind a seam core already had.
- The empirical cluster is re-sampled per trip rather than once per agent. This changes empirical
  results by design.
- Nine build and publish scripts moved to `scripts/`.

### Fixed
- Region navigation had returned the shortest path on every OD pair, barrier sub-goals were never
  generated, and on-route marks had never been inserted by any version of this code. Each gated on
  an `agentKnown*` set that is empty for an agent whose cognitive map is never individualised;
  `CognitiveMap` now answers with the community map for those agents.
- `CognitiveMap.getWayfindingEasinessThreshold` was an unimplemented stub returning 0, so the
  on-route-mark loop ended before its first iteration.
- Two cityImage scenarios were one configuration: `activateLandmarks()` matched the substring
  `LANDMARKS` before the `LOCAL` / `DISTANT` qualifier.
- `SharedCognitiveMap.edgesWithinParks` and `edgesAlongWater` had no writer anywhere, so five night
  mechanisms read empty sets. They are derived from the per-edge attributes `BarrierIntegration`
  already writes.
- Region navigation latched off for the rest of an agent's life, because three sites disabled it by
  writing to properties that outlive the trip.
- `EmpiricalAgent` assigned its route field directly, so no empirical run recorded planned metres.
- `RegionBasedNavigation.findNextGateway` collected into a `ConcurrentHashMap` and broke ties on
  identity-hash order, so one seed gave two answers.
- `RouteProperties.cumulativeLandmarkness` summed two parallel streams, and floating-point addition
  is not associative.
- `SharedCognitiveMap` held 17 static mutable collections and reset none, which the REST dashboard's
  repeated runs need.
- `PedSimCity.sightLines` was set to null to free memory and never restored, so a second run in one
  JVM failed before importing anything.
- `-Pslow-tests` did not exist, although the pom's own comment named it.
- `PathFinder.routeSequence` holds the sub-goal loop once. The three copies had drifted; one
  corrected edge directions from the wrong end of the leg.
- Lighting pipeline: a lamp up to 5 m inside a building footprint is mounted on it and is no longer
  occluded by it — 5,092 of Torino's 99,742 lamps, which had contributed nothing.

## 2026-09-14

### Changed
- `LearningAgent` extends `ActivityAgent` and `CommuterAgent` is folded in, so learners get the
  persona, the agenda and the commute mode choice. This changes learning results.
- Pedestrian-volume exports aggregate on the date's own sunrise and sunset; the columns are `LIGHT`
  and `DARK` rather than `DAY` and `NIGHT`.
- `TimePars.SIMULATION_START_DATE` takes a value on the command line. Every run before this was
  1 June, the shortest night of the year, in a module about darkness.
- Formatting is enforced by spotless with google-java-format, applied by `pre-commit` and checked by
  `pre-push`.
- Opening windows may come from a city file (`purpose.<NAME>.open`, `.close`, `.stayMinutes`,
  `.staySigma`).

### Fixed
- A seed did not reproduce a run across machines. `NodeGraph` and `EdgeGraph` override no
  `hashCode`, so hash-keyed collections iterated in identity-hash order and `WorkplaceChoice.draw`,
  which picks by position, chose a different workplace per JVM. Three sites became `LinkedHashMap` /
  `LinkedHashSet`.
- The learning module had never completed a day: seed memory was angular-routed whatever the agent's
  route choice; `applyDecay` took its percentile threshold before decaying and compared it after;
  and `buildBasicMemory` discarded four of every five cognitive-map rebuilds.
- Commuting was refused after dark, which deleted Turin's winter commute — the most routine walking
  there is, for the population most exposed to unlit streets.
- A fleeing vulnerable agent did not avoid the edge it was fleeing, so a bypass could run down it.
- `LocalHeuristicMode.NONE` resolved as angular, through a final ternary that tested "is it
  distance".
- `Persona.sample` thins the student share by `ActivityPars.youthEmploymentRate` instead of counting
  the employed young twice.

### Added
- `--jobs=N` reports replicate mean, sample sd and range. The first measurement put the sd at 6.5%
  of planned metres, which is the floor any claimed effect has to clear.
- `RemoteLauncher` has a `main`, so remote runs are reachable as a command.

### Performance
- `CognitiveMap.readjustCognitiveMap` walks the network's nodes once against an STRtree of prepared
  polygons: 16 learning agents went 4 m 10 s → 2 m 45 s.

## 2026-09-13

### Changed
- Release is a count of departures in every tier. The metres budget is gone, with
  `Pars.metersPerDay`, `TripDistanceBands`, the carried residual and four `TravelDemand` seams no
  implementation needed.
- Trip distance is a walked route length (`Pars.minRouteLength` / `maxRouteLength`), converted to the
  straight line a node lookup needs through `NetworkCircuity.straightLineFor()` — the one place that
  division happens.
- `NetworkCircuity` moved to core and is measured in `Environment.prepare()`, so a bare core run
  measures it.
- Per-city configuration: `activity.parameters.CityConfig` reads `<City>.properties` before the
  command line. Run switches are refused with a warning, since they choose an experiment rather than
  a place, and every key is reported as applied, refused or unplaced.
- `SimulationModule.parameterClasses()` is one list, consulted by both the command line and the city
  file. Module parameters had previously to be picked up a second time by hand or be dropped in
  silence.
- cityImage and empirical became modules, with launchers and parameters reachable from the command
  line.

### Fixed
- Angular-change routing iterates every incident dual centroid rather than the single best-aligned
  one: 0 fallbacks and 0 unknown dual endpoints on a Torino day, against 92 of 420.
- An unroutable trip widens the search to the full network instead of being lost, counted in
  `RouteTrace.fullNetworkEscalations`.
- `roadDistanceSequence` returned its last leg rather than the whole sequence, which had been true
  since March 2026.
- A headless run constructed an AWT frame, so the documented headless invocation threw under
  `-Djava.awt.headless=true`.

### Removed
- The AWT GUI, 15 classes. Entry points are `pedsim.<module>.launcher.<X>Launcher`.

## 2026-09-12

### Fixed
- Runs were never reproducible: `Engine(StateFactory)` seeded from `System.currentTimeMillis()`, and
  that is the constructor every headless run reaches. `Pars.seed` is a parameter now, fixed at
  20260912, with `--seed=-1` for a clock seed, logged at startup.
- Network circuity was never measured. `NetworkCircuity` discards a pair whose route reports a
  non-positive length, and `Route.getLength()` returned zero in every released GeoMason-light, so
  the measurement bailed out and the fallback stood. Measured: Barcelona 1.174, Paris 1.174,
  Muenster 1.231, Torino 1.292, Melbourne 1.543.
- The city's latitude was a hard-coded 53.4 — Liverpool — applied to every city. Turin is 45.069, an
  error of 1 h 20 m of darkness a day.
- `cityImage` and `social` had not compiled for some time; the default profile excludes both, so no
  ordinary build noticed.
- `RouteNovelty` divided by zero and `RouteComplexity` returned zero for every route, both
  consequences of the same zero-length routes.

### Performance
- An activity day at 423 agents went from about 25 minutes to about 150 seconds. The cost was
  `sim.graph.Islands`, quadratic in three separate places and unbounded in `mergeConnectedIslands`,
  reached once per agent from `NetworkBuilder.buildKnownNetwork`.

### Changed
- Street lighting is one photometry module (`pipeline/lighting.py`). The summation cutoff, derived
  from the inventory at 112.5 m, is separated from the 5-lux service level (EN 13201-2 class P4, via
  UNI 11248); illuminance adds, so a cutoff at the service level discarded ten lamps contributing a
  lux each.
- Education has its own distance decay and commute curve, fitted to the study rows of the ISTAT
  matrix.
- Module boundaries: `LearningPars` moved to `learning/parameters`, `CoreTravelDemand` became
  `BaselineTravelDemand`, and the working day moved to the activity tier — employment had been a
  property of every pedestrian the model can represent. `BarrierPreference` and `PopulationPars`
  removed as dead; the survey quantities they held are in `Muenster_clusters.csv` per cluster.

## 2026-09-11

### Changed
- Travel demand left the state class. `AgentReleaseManager` had asked `PedSimCity` fourteen
  questions about two unrelated things; they are `TravelDemand` and `RouteTrace` now, reached
  through `state.travelDemand()` and `state.trace()`.
- The commute is generated rather than drawn: `planMandatoryDeparture` gives each agent a departure
  minute inside its persona's start window when it has a workplace, walks to it and attends that
  day. `ActivityPars.walkedTripsPerPersonPerDay = 0.51` replaces `tripChainsPerPersonPerDay = 0.21`,
  which was the same survey figure with a chain length already divided into it.
- The walk-share curve split in two, commuting and discretionary: a commute is walked far less at
  the same distance, and one pooled curve is why the model walked 47% of work commutes where Turin
  walks 16.3%. Fitted against the ISTAT *Matrice del pendolarismo*: `walkShareCommuteWorker` 0.163,
  `walkShareCommuteStudent` 0.380, workplace decay β = 1.0, distance floor 0 m.

## July 2026

### Fixed
- **Spatial indexing & trajectory recording** — corrected indexing/recording
  issues that produced wrong trajectories and lookups (`daf61ab`).
- **Optional dual graph & landmark data** — import now degrades gracefully when a
  city ships no dual graph or no landmark scores instead of failing (`da6a161`).
- **A/B light-testing visuals** — restored day/night sky colour, fixed lux-metric
  IDs, trail fade-out, camera-follow panning math and auto-cancel on manual
  zoom/pan, tether rendering, and neutral road colouring when lights are off
  (`bc97fc7`, `c95e331`, `7bcadcd`, `edfb26f`).
- **HTML export** — fixed a Java string-literal size-limit compilation error in
  `HtmlExporter` (`033e275`) and a template syntax error that broke the map
  canvas (`3fc6e6e`).
- **Dashboard** — removed the stale weather control and fixed blank results pages
  caused by a missing `<style>` tag (`a0ea093`).

### Changed / Performance
- **Dijkstra pathfinding** — performance improvements and RNG cleanup (`ba8ac99`).
- **Time model** — day-of-week traffic patterns added; simulation step reduced to
  5 minutes (`d519901`).
- **Per-run GIS loading** — GIS preload deferred to each run; day/night hours made
  configurable (`4938c4c`).
- **Census-driven population** — population sourcing wired through the modules
  (`895200c`).
- **A/B testing support** and a refactor of agent movement creation (`82f7364`).

### Data & build
- **`inputData/` reorganisation** — raw source data consolidated under
  `inputData/` (`2859e8e`).
- **Pipeline refactor** — added step 0, centralised paths, consolidated the
  city/census adapters; new city-preparation launcher and refactored Windows
  build scripts (`e055461`, `0442c48`, `503895c`, `db74723`).
- **Census ISTAT alignment** — the raw census layer now keeps the original ISTAT
  field names (`P*`, `SEZ21_ID`, `COD_TIPO_S`, …); the ISTAT→friendly translation
  lives in the `<City>_census_metaData.xlsx` workbook (an `EnglishFieldName` column
  on both sheets), and `01_census_istat.py` reads the raw by its ISTAT names and
  applies that mapping — so the enriched census the sim loads carries friendly names
  only, with no ISTAT codes leaking through.

### Visualisation & publishing
- **Results site on Cloudflare Pages** — `publish_site.py` stages the self-contained
  result pages into a per-city static site (a PedSimCity overview plus one `/<City>`
  sub-page each) and deploys it to Cloudflare Pages, live at
  [pedsimcity.inclusivestreets.org](https://pedsimcity.inclusivestreets.org). It
  rebuilds the staging folder each run (so removed runs drop off the site) and works
  before the first run (empty-state landing).

---

## June 2026 — module restructure & night simulation

The largest month of the cycle: the codebase was split into a reusable **core**
plus runnable **modules**, the night-lighting simulation matured, and the
visualisation stack was rebuilt.

### Added / Changed (architecture)
- **Module architecture** — core decoupled from activity/night datasets; added a
  `SimulationModule` abstraction, a REST API, and a `SimulationLauncher`; core
  clearly separated from runnable simulations, with extensibility hooks and
  `NightEngine` overrides (`c0b2dea`, `20b1205`, `cbd473d`, `6bee7ac`, `da6a161`).
- **Night module** — hourly scenarios and night detection, per-edge measured lux
  and counts, directional entrance-lighting, and an illuminated-edges → graph
  join; lighting logic and lux tracking refined throughout.
- **Data pipeline** — restructured with dedicated lighting steps, Windows build
  scripts, and per-module READMEs.
- **Dashboard** — full redesign to a light "SaaS" theme with summary tabs; the
  laggy Streamlit dashboard was replaced by a fast Leaflet HTML dashboard served
  over HTTP.

### Fixed (critical)
- **OOM / memory leak** — route caches bounded with an LRU policy to stop
  out-of-memory crashes (`4ff3699`).
- **Thread-safety** — fixed static-state races from concurrent runs, ensured
  `AgentReleaseManager` is closed in a `finally`, and synchronised environment
  initialisation (`20b1205`, `e8419d4`, `9ad733e`, `e5e0afb`).
- **NullPointerExceptions** — `buildResidenceProbabilities` (`7fcc4fb`),
  `AgentMovement.edgesToAvoid` during night rerouting (`813af96`), `Agent`
  constructor light-sensitivity init (`da4504b`), and `Environment` (`28eaae3`).
- **Dijkstra / routing** — NPEs, out-of-bounds in `cleanDualPath` for short
  sequences (`676f2c5`), compilation mismatch on returned barriers type
  (`685f4b1`), night trip-skipping, and original-route-aware bypass rerouting.
- **Agents** — corrected origin placement and destination selection (`7a45519`),
  release logic (`c97790b`), and day/night travel durations plus stuck
  visualisation markers (`4a39d60`); a batch of "4 critical simulation bugs"
  (`61b88dd`).
- **Dashboard accuracy** — zero-volume bug fixed by snapshotting `volumesMap`
  before clearance (`e53e27e`), agent colouring and live-lux display corrected
  (`793a6ac`), road-layer overlap ordering (`edf1e90`), and constant road
  thickness to avoid distortion (`3653de6`).
- **Live telemetry** — served via HTTP with CORS and load-time polling
  (`75a8f5a`).
- **GUI parameters** — days/population/% now actually applied on Run (`e843c12`,
  `ae40df6`).
- **Torino paths** — city name corrected to `Torino` and illuminated-edges path
  moved to the standard `cityName` prefix (`c185d9e`); Torino GIS restored to Git
  LFS with a pre-commit guard (`170c21c`).

---

## March–May 2026 — earlier stabilisation

Groundwork that made the Torino night runs usable and the engine
concurrency-safe.

### Fixed
- **Landmark navigation** — initialise heuristics for safe access and skip local
  landmark logic when a city (e.g. Torino) has no landmark setup, which had been
  crashing navigation (`474f9dc`, `334f9b9`).
- **Census & centroids** — hardened census loading and made centroid handling
  null-safe (`5684b42`, `edc5367`).
- **Concurrency** — fixed static state being overwritten by concurrent runs and
  added Engine/Environment synchronisation; default city set to `TorinoCentre`
  (`9041d85`, `300196c`, `7fd2097`).
- **Building data guard** — prevented simulation freezes by skipping DMA
  building-location searches when no building layer is loaded (`e9e63e7`).
- **Input data** — fixed data problems, zone/node overlaps, and multi-layer input
  loading errors (`3db1bb2`); resolved layer issues (`7f9465a`).
- **Crashes** — fixed a critical crash on empty routes (`4a16827`) and an NPE in
  Dijkstra (`ae00a97`).
- **Applets** — fixed parameter mapping and compilation errors across the applets;
  preloaded map data at startup for immediate rendering.

### Added
- Night applet runnable for Torino (`629fd3b`, `#5`); REST API + dashboard
  groundwork and map preloading.
