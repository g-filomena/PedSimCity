---
title: "The ODD of PedSimCity: cityImage (delta)"
author: "Gabriele Filomena, Department of Geography and Planning, University of Liverpool"
---

This is a delta-ODD (Grimm et al., 2020): it describes only what the cityImage module adds to or
changes in the core of PedSimCity, whose full ODD is `core.md`. Elements not mentioned here are as
in the core.

# 1. Purpose and patterns

The cityImage module addresses research questions related to the inclusion of cognitive maps in the
behavioural architecture of the agents:

- How can cognitive maps and human spatial behaviour be incorporated into agent-based models of
  pedestrian movement in cities?
- To what extent does enhancing the complexity of the agents' cognitive representational
  capabilities increase the power of pedestrian movement simulation models to generate realistic
  pedestrian patterns?

We follow the *docking* framework described by Axtell et al. (1996) whereby two models - a benchmark
simple one and a model with added complexity - are aligned to assess the differences (Sun, 2005)
brought by the more complex model. The scenarios are built following a step-wise approach (the urban
elements are introduced separately one by one before deeming them "necessary") to assess how the
inclusion of certain meaningful urban elements in the cognitive map of the agents generates
different, more plausible micro-, meso-, and macro-level patterns as compared to the ones generated
by cost-based scenarios. In this sense, we distinguish:

- *Cost-based* scenarios (benchmark models), populated with agents who only employ road costs to
  generate their route (i.e. road distance and cumulative angular change - a measure of change of
  direction).
- *Elements-based* scenarios (complex models), populated with agents enriched with knowledge about
  certain urban elements.

*Testing landmarks.* The inclusion of landmarks (on-route marks and distant landmarks) in the agents'
cognitive map is assessed against more traditional agent conceptions. For details, see Filomena
and Verstegen (2021). *Testing urban subdivisions.* The inclusion of regions and barriers in the
agent's cognitive map is assessed separately and in combination, against more traditional agent
conceptions. For details, see Filomena et al. (2020).

*Against pedestrian counts.* The module is also used to ask which route choice models - shortest
path, least angular change, and the element-based models, alone and combined - reproduce how
pedestrian flow is distributed across Melbourne's footpaths, and whether any of them does so better
than the shortest path. The protocol (stages, measures, the rules fixed before scoring) is
`src/main/java/pedsim/cityimage/CALIBRATION_VALIDATION.md`.

## Patterns

Besides the patterns of the core, the module uses:

- The deviation of each route from the road-distance shortest path between the same origin and
  destination, `length_r / length_s`, summarised per scenario (Filomena et al., 2020).
- The landmarkness accumulated along the routes, and the number of meaningful elements encountered
  (Filomena and Verstegen, 2021).
- The share of pedestrian volume at each of Melbourne's counters, compared with the observed share by
  Kendall's tau-b across counters (Melbourne series).

# 2. Entities, state variables, and scales

The agent of this module (*CityImageAgent*) represents one route choice model: it is given a
*scenario*, the route choice model the scenario stands for (Table 5), and a list of OD pairs to walk.
It has no home, no work and no day: it walks its OD pairs one after the other, starting the next as
soon as it reaches a destination.

**Table 5.** Scenarios and the route choice model each stands for.

| Scenario | Route choice model |
|---|---|
| ROAD_DISTANCE | road distance minimisation |
| ANGULAR_CHANGE | least cumulative angular change |
| LANDMARKS_DISTANCE, LANDMARKS_ANGULAR | on-route marks and distant landmarks, with a road distance or angular change local heuristic |
| LOCAL_LANDMARKS_DISTANCE, LOCAL_LANDMARKS_ANGULAR | on-route marks only, with either local heuristic |
| DISTANT_LANDMARKS_DISTANCE, DISTANT_LANDMARKS_ANGULAR | distant landmarks only, with either local heuristic |
| DISTANT_LANDMARKS | distant landmarks alone: the metres walked, less the more a landmark is in sight |
| REGION_DISTANCE, REGION_ANGULAR | region-based navigation, with either local heuristic |
| BARRIER_DISTANCE, BARRIER_ANGULAR | barrier-based navigation, with either heuristic |
| REGION_BARRIER_DISTANCE, REGION_BARRIER_ANGULAR | regions and barriers combined, with either local heuristic |

The environment carries, for each node *n*, three sub-sets of buildings (Filomena and Verstegen,
2021):

- *B_n*: the set of local landmarks at the junction; all the buildings within a certain distance *q*
  (`distanceNodeLandmark`, 50 m) from the junction.
- *V_n*: the set of visible global landmarks (with *g_b* > *y*, `globalLandmarkThresholdCommunity`,
  0.30) from the node *n*, located at least *r* metres away from it (`threshold3dVisibility`,
  300 m). Visible buildings from a location are identified by constructing 3d sight lines.
- *A_n*: global landmarks (with *g_b* > *y*) within a buffer of *x* metres around *n*
  (`distanceAnchors`, 2,000 m, the best `nrAnchors`, 25); they guide the agent when the node *n* is
  selected as a destination.

Regions are network partitions; a *gateway* consists of a pair of nodes: an exit node from a certain
region and a linked junction that belongs to an adjacent region, an entry node.

# 3. Process overview and scheduling

For each job, a single set of OD pairs is generated, and one agent per scenario walks the same set,
so that the scenarios are compared on identical demand. An agent does not form an individual
cognitive map: it plans with the community cognitive map (the elements everyone in the city is
taken to know) and routes on the full street network. When an agent has completed all the trips it
was assigned with, it is removed from the list of the "active" agents. Once the list of the agents
in a simulation is empty, the corresponding job is finished and the results are passed to the main
handler.

# 4. Design concepts

## Objectives

- All the agents' objective is to reach their destination.
- Benchmark agents try to minimise road costs (distance or angular change) for reaching their
  destination.
- All the element-based agents' objective is to minimise road costs locally, while making use of
  other navigational cues or strategies:
  - Some agents try to maximise the 3d visibility of distant landmarks around their destination,
    i.e. keeping them in sight while walking.
  - Some agents identify on-route marks that help them facing the navigational complexity of the
    environment.
  - Some agents reshape their route choice behaviour pushing themselves towards orienting barriers,
    i.e. rivers, parks, major roads.
  - Some agents define a region-based global path before making use of road costs.
  - Some agents may try to walk along attractive natural elements, others may avoid walking along
    major roads or unpleasant urban elements, others would tend to do both.

## Sensing

An agent plans among the elements of the community cognitive map: its gateways, barrier sub-goals
and on-route marks are chosen among the places everyone in the city is taken to know. It routes on
the full network.

## Stochasticity

Stochasticity is used to model the definition of the OD matrix as well as the perception of road
costs (Eq. 1 below). Furthermore, stochastic preference parameters direct the perception of the
costs of street segments located near barriers (Eq. 6).

## Emergence

The results are not shaped by the OD matrix definition or other randomised processes as the ABM is
run as a Monte Carlo simulation for a certain number of runs; this number of runs was set by
observing when the patterns would become stable.

## Observation

As in the core, by scenario: volumes per street segment, routes, and the deviation of each route
from the shortest path between the same OD pair.

# 5. Initialization

One agent per scenario is initialised. The design (`stringMode`) sets the scenarios, the trips and
the runs:

| Design | Scenarios | Trips per agent | Runs |
|---|---|---|---|
| Testing Landmarks | the nine landmark scenarios (Table 5) | 255, as many as the pedestrian observational routes used to validate the model | 50 |
| Testing Urban Subdivisions | the eight region and barrier scenarios, with both local heuristics | 2,000 | 10 |
| Testing Specific Route Choice Models | as chosen by the user (all fifteen in the Melbourne series) | as set | as set |

The OD pairs are generated prior to starting each run:

1. An origin node is selected from the whole set of nodes of the street network.
2. A destination node is picked at a certain distance from the origin:
   - *Testing Landmarks*: a distance equal to the length (±50 m) of a randomly chosen trajectory
     belonging to the observational dataset employed for the model evaluation.
   - *Testing Urban Subdivisions*: as distant in metres as a random number between 1,000 and 3,000.
   - otherwise, a walked route length between `minRouteLength` and `maxRouteLength` (900 and 2,700
     m), or, with `routeLengths`, a length drawn from an observed distribution of walking trips
     (e.g. VISTA's for the City of Melbourne); the destination is then the node whose shortest-path
     distance from the origin is nearest the length.
3. The pair is added to the set of OD pairs, which is in turn input into each scenario.

With `weightODByFloorArea`, origins and destinations are drawn in proportion to the floor area of the
buildings attached to each node, rather than uniformly over the network.

# 6. Input data

Besides the layers of the core:

- Landmark scores on the buildings (visual, structural, cultural and pragmatic; global and local
  landmarkness) and sight lines from nodes to global landmarks, computed by the cityImage library.
- Regions: network partitions computed by modularity optimisation on the dual graph of the street
  network, with angular weights.
- Testing Landmarks: a set of distances, `<City>_distances.csv`, derived from the observational
  routes; this is used to derive the distances between the origin and destination when generating
  the OD matrix.
- With `routeLengths`, a distribution of walked lengths, e.g. `Melbourne_walkLengths.csv`.
- The Melbourne series is scored against the City of Melbourne's Pedestrian Counting System
  (prepared outside this repository, in PedSimCity-observed).

# 7. Submodels

## 7.1 Perceived cost

In all the scenarios, the perceived costs of distances and turn angles are modelled as stochastic
variables to account for people's rough perception of distances and turn angles. The perceived cost
*i_e* of a street segment (edge) *e* is defined as:

*i_e = cost_e + Z_f · σ · cost_e*, with *Z_f ~ N(0, 1)* (Eq. 1)

where *cost_e* is the actual cost of the segment and *σ* is the standard deviation
(`perceptionErrorSD`, 0.10). Thus, the deviation from the actual cost is relative, i.e. the
perception error is typically larger for longer segments or more abrupt turns.

## 7.2 Landmarkness

Landmarkness is the combination of visual, structural, pragmatic and cultural components. The
global landmarkness of a building *b* is defined as:

*g_b = α·(v_b − min v_U)/(max v_U − min v_U) + β·(s_b − min s_U)/(max s_U − min s_U) +
γ·(c_b − min c_U)/(max c_U − min c_U) + δ·(p_b − min p_U)/(max p_U − min p_U)* (Eq. 2)

where *v_b*, *s_b*, *c_b* and *p_b* are the visual, structural, cultural and pragmatic landmark
scores of a building *b*, and *α*, *β*, *γ* and *δ* are the weights of these components, rescaled
within the entire set of buildings in a case study area (set *U*). Likewise, the local landmarkness
*l_b* of a building is computed within the adjacent buildings inside a buffer of *f* metres around
*b* (set *T*), with different weights (Eq. 3). Both *g_b* and *l_b* are rescaled across the whole
set of buildings *U* to range from 0 to 1. A *distant landmark* is a building visible from several
junctions and endowed with high city-level landmarkness *g_b*; an *on-route mark* is a local landmark
at a decision point.

## 7.3 Selection of intermediate decision points with on-route marks

When formulating a route, the agent is able to represent the external environment and take spatial
decisions only within a certain distance between the origin (or a successive intermediate location)
and the destination. Such a search space is identified on the basis of the perceived wayfinding
complexity between the current location of the agent and the destination. If the wayfinding
easiness is lower than a threshold (`wayfindingEasinessThresholdCommunity`, 0.95), the agent needs
on-route marks to find its way towards the destination. It considers a set of known junctions that
are vivid in its representation of the environment (the salient junctions, above the
`salientNodesPercentile`, 0.90), evaluates them in relation to local landmarkness, using the set
*B_n*, and chooses the best one as an intermediate decision point, by its attractiveness:

*a_n = k_n·ρ + τ·(e_{c,d} − e_{n,d}) / e_{c,d}* (Eq. 4)

where *k_n* represents a score of local salience of the landmarks at the node *n*, *e_{c,d}* is the
Euclidean distance between the current location of the agent and the destination *d*, and
*e_{n,d}* the Euclidean distance between the candidate node *n* and *d*; *ρ* and *τ* are the
weights of the two components. The agent reassesses the wayfinding easiness from the chosen
decision point, and looks for a further one until the space around the destination can be
conceived. A global path is formulated by joining the different chunks of the route.

## 7.4 Distant landmarks

When the agent has identified a sequence of intermediate decision points, the cost minimisation
heuristic is combined with a maximisation of the distant landmarks' visibility. For each node *n*
more distant than *r* metres from the destination, a score is computed as:

*h_n = max(g_b · e_{n,d} / e_{b,d})*, with *b ∈ (V_n ∩ A_d)* (Eq. 5)

where *V_n* is the set of visible buildings from the node *n* and *A_d* the set of orienting
landmarks around the destination node *d*. The cost of a segment is its local-heuristic cost
multiplied by *1 − w·h_n*, with *w* = `globalLandmarknessWeightDistanceCommunity` (0.85) for road
distance and `globalLandmarknessWeightAngularCommunity` (0.95) for angular change. In the
DISTANT_LANDMARKS scenario there is no local heuristic: a segment costs its length multiplied by
*(1 − h_n)^k*, with *k* = `distantLandmarksStrength` (1, not calibrated). At *k* = 0, and where no
landmark is in sight, the route is the shortest one; the higher *k*, the longer the detours to keep a
landmark in sight.

## 7.5 Region-based navigation

The region-based route choice model is structured in two planning levels:

1. *Coarse plan - sequence of regions*: from its current location, the agent selects the next
   region to visit by choosing the most favourable gateway amongst viable candidates. A gateway pair
   is viable when the exit node is closer to the destination than the current location, and the
   exit and entry nodes are in the direction of the destination (within a 140° cone). The agent
   selects the least deviating gateway pair, and repeats the process from the new entry node till
   the region of the destination node is reached. Region-based navigation is used only when the
   destination is farther than `regionNavActivationThreshold` (500 m).
2. *Fine plan - intra-region path*: when entering a new region, the agent uses a local minimisation
   heuristic within the region to fill the gap between the current entry node and the next exit node.

## 7.6 Barrier-based navigation

Barriers are water bodies (rivers, lakes, canals, sea coasts), parks, railways, and major roads. From
its current location (initially the origin):

- The agent looks for barriers in a 70° field of view towards the destination. Barriers that are
  more distant from the current location than the destination are disregarded.
- When more than one barrier is identified, the farthest water body barrier is chosen; if no water
  bodies are identified, the agent picks the farthest park barrier, if any, or, otherwise, the
  farthest viable severing barrier.
- The closest node to the agent's location, amongst the ones adjacent to the identified barrier, is
  selected (barrier sub-goal) and reached by the local heuristic.
- The agent reiterates the previous steps from the new location. If no more barriers are detected,
  the agent finally moves to the destination.

Furthermore, natural barriers reduce the perceived cost of the segments along or within them (in
the case of parks), and severing barriers increase the perceived cost of the segments aside them
(or of the segments themselves):

*i_e = cost_e · Z_d*, with *Z_d = min(N(0.70, σ²), 1.00)* if *e* lies along or within a natural
barrier, and *Z_d = max(N(1.30, σ²), 1.00)* if *e* constitutes or lies along a severing barrier
(Eq. 6)

The means (`naturalBarrierFactor`, `severingBarrierFactor`) were chosen subjectively as they proved
to elicit differences in the agents' behaviour without affecting the plausibility of the routes.
For all the other segments, costs are modelled as in Eq. 1. Which barriers act as sub-goals
(`barrierType`: all, positive, negative, separating) and whether the preference and the aversion
apply (`preferenceNaturalBarriers`, `aversionSeveringBarriers`) are parameters.

## 7.7 Regions and barriers combined

The region-barrier based route choice model is structured in planning levels that move from an
initial coarse plan to local, finer, decisions:

1. *Coarse plan: sequence of regions*, as in 7.5; this high-level plan can be partially revised.
2. *Fine plan: barriers identification within the region*: when the agent enters or starts in a new
   region, it retrieves information about main nodes and barriers; a barrier sub-goal is possibly
   identified and the coarse plan is fed with new information.
3. *Fine plan: intra-region path formulation*: the agent adopts the local heuristic to define an
   intra-region path, either between the current location and the exit node or between the current
   location and a barrier sub-goal.
4. *Fine plan: potential readjustment*: when reaching a barrier sub-goal, a more favourable exit
   node could be picked, and the intra-region path is formulated again.

When making use of the local heuristic, the costs of the street segments are perceived as in 7.6.

# References

Axtell, R., Axelrod, R., Epstein, J. M., and Cohen, M. D. (1996). Aligning simulation models: A case
study and results. *Computational and Mathematical Organization Theory*, 1(2):123-141.

Filomena, G., Manley, E., and Verstegen, J. A. (2020). Perception of urban subdivisions in
pedestrian movement simulation. *PLoS ONE*, 15(12):e0244099.

Filomena, G. and Verstegen, J. A. (2021). Modelling the effect of landmarks on pedestrian dynamics
in urban environments. *Computers, Environment and Urban Systems*, 86:101573.

Grimm, V. et al. (2020). The ODD protocol for describing agent-based and other simulation models: A
second update to improve clarity, replication, and structural realism. *Journal of Artificial
Societies and Social Simulation*, 23(2):7.

Manley, E., Orr, S., and Cheng, T. (2015). A heuristic model of bounded route choice in urban areas.
*Transportation Research Part C: Emerging Technologies*, 56:195-209.

Sun, R. (2005). Prolegomena to Integrating Cognitive Modeling and Social Simulation. In Sun, R.,
editor, *Cognition and Multi-Agent Interaction: From Cognitive Modeling to Social Simulation*, pages
3-26. Cambridge University Press, Cambridge, UK.
