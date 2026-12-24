---
title: "The ODD of PedSimCity: core"
author: "Gabriele Filomena, Department of Geography and Planning, University of Liverpool"
---

This document describes the core of PedSimCity following the ODD protocol, second update (Grimm et
al., 2020). The core is the base every PedSimCity module builds on; each module is described by a
delta-ODD that refers to this one and states only what the module adds or changes:

| module | delta-ODD | builds on |
|---|---|---|
| activity | `activity.md` | core |
| night | `night.md` | activity |
| cityImage | `cityimage.md` | core |
| empirical | `empirical.md` | core, cityImage |

# 1. Purpose and patterns

The purpose of PedSimCity is to simulate the movement of pedestrians across large urban areas.
PedSimCity has been developed with the aim to accommodate empirical findings and theories on the
role of *cognitive maps* - spatial mental models of the external environment - in spatial behaviour
in an Agent-Based Model (ABM) of pedestrian movement in cities. The knowledge regarding meaningful
urban elements stored in people's cognitive maps has proven to shape route choice behaviour, a set
of behavioural and cognitive processes that refer to the formulation (and further situated
readjustments) of a route between an origin and a destination.

The core contains what every application of the model shares: the street network and the urban
elements of a city, the agents' cognitive maps, the route choice models, the movement of the agents
along the street network, and a simulated day in which agents leave home, walk to a destination and
walk back. On its own, the core is a skeleton rather than a model of a particular phenomenon: where
agents go, why and when is left to the modules. The research questions are therefore stated in the
delta-ODD of each module.

## The ABM patterns

The patterns used to evaluate and assess the model refer to a) *micro-*, b) *meso-* and c)
*macro-level* patterns. Micro-level patterns refer to the examination of individual routes.
Meso-level patterns represent the volumes of pedestrian agents recorded per street segment (e.g.
the volumes of agents that crossed a certain street segment, by hour of the day, in each scenario).
Finally, macro-level patterns refer to average characteristics of the routes formulated across a
certain scenario or configuration (e.g. average length, number of meaningful elements encountered,
number of junctions crossed, metres walked per agent). Meso- and macro-level patterns can be
obtained and analysed following these steps:

1. Running the ABM as a Monte Carlo simulation (several runs, each with its own seed).
2. Computing summary values (mean or median) per street segment across the runs, for each scenario
   or configuration.
3. Computing summary values for the characteristics of the routes generated across the runs within
   each scenario or configuration.

Which patterns a module is evaluated against, and against which observations, is stated in the
module's delta-ODD.

# 2. Entities, state variables, and scales

An *agent* in the model represents a pedestrian. An agent is featured by a set of variables that
regulate its basic movement across the environment (Table 1). In addition, an agent has attached a
*route choice model* and a set of properties that define its route choice behaviour for the trip it
is walking (Table 2), and a *cognitive map* (Table 4).

The *environment* is characterised by a set of geographical layers (Table 3):

- A graph representation of the *street network*, including *nodes* (junctions) and *edges*
  (street segments).
- A set of *buildings*, with their land use and, when computed, their landmark scores.
- Natural and artificial *barriers* (rivers and water bodies, parks, railways, major roads).
- *Regions*, or districts; regions are formalised on the basis of the membership of nodes and edges.

**Table 1.** The *Agent* entity and its variables.

| Variable | Description |
|---|---|
| agentID | Unique identifier for the agent |
| homeNode | The node where the agent lives |
| workNode | The node where the agent works, if any; with the home node, it anchors the agent's cognitive map |
| status | What the agent is doing: walking, going home, at a destination, waiting at home, or away (travelling by a mode the model does not simulate) |
| originNode | Starting node for the current route |
| destinationNode | Destination node for the current route |
| route | The route being walked: its sequence of nodes and of directed edges |
| currentLocation | Geometric representation of the agent's location |
| timeAtDestination | The step at which the agent leaves the destination it has reached |
| tripsDone | Counter for the number of trips completed by the agent |
| metersWalkedDay, metersWalkedTot | Metres walked on the current day and in the whole run |
| random | The agent's own random number generator, seeded from the model's seed |

**Table 2.** The route choice model (*RouteChoiceModel*) and the properties a trip is planned with
(*AgentProperties*). The route choice model is an immutable description of how the agent chooses a
route; the properties are a working copy rebuilt from it at the start of every trip.

| Variable | Description |
|---|---|
| strategy | Pure minimisation of a road cost, or element-based navigation |
| minimisationMode | The road cost minimised: road distance or cumulative angular change |
| localHeuristic | The road cost used as a local heuristic between sub-goals, for element-based navigation |
| usingLocalLandmarks | Using local landmarks as on-route marks |
| usingDistantLandmarks | Using distant (global) landmarks as orienting cues |
| regionBasedNavigation | Using region-based navigation |
| barrierBasedNavigation | Using barriers as sub-goals |
| landmarkType | Type of landmarks for navigation (local or global) |
| barrierPreferences | Preference for natural barriers, aversion to severing barriers, the type of barrier used as sub-goals (all, positive, negative, separating) |

**Table 3.** PedSimCity environment variables.

| Variable | Description |
|---|---|
| network | Graph representation of the street network (nodes and edges) |
| junctions, roads | Geographical layers of the nodes and edges |
| buildings | Buildings in the case study area, with land use and landmark scores |
| barriers | Natural and artificial elements considered as barriers |
| sightLines | Lines of sight from nodes to global landmarks |
| regionsMap | Maps IDs to region entities |
| gatewaysMap | Maps pairs of nodes to gateways, the junctions where a street leaves one region for another |
| nodesMap, edgesMap | Map node and edge IDs to node and edge entities |
| networkCircuityFactor | The ratio of walked to straight-line distance, measured on the network at start-up |
| flowHandler | Manages the collection of data regarding the distribution of pedestrians across the street network |
| agentsList | List of agents |

**Table 4.** The *CognitiveMap* variables.

| Variable | Description |
|---|---|
| community known network | The nodes and edges everyone in the city is taken to know: primary and secondary roads (and tertiary, optionally), with their sidewalks where the network gives the class of the street (Section 6), the city-centre regions, the salient junctions |
| agent known network | The agent's own known network: an *activity bone* around its anchors (home, work) fused with the community known network |
| known regions, barriers, landmarks | The regions, barriers and local and global landmarks the agent can use when planning |
| anchors | The places the activity bone is built around |
| spatialAbility | The agent's sense of direction, drawn from the Santa Barbara Sense-of-Direction scale |

Each agent is equipped with a cognitive map. The community cognitive map, shared across the agent
population, includes information about the environment: the street network everyone in the city
is taken to know, the regions, the barriers, and the global and local landmarks. Global landmarks and
local landmarks are defined on the basis of general parameters from the set of buildings (e.g. local
landmarks are buildings whose salience score is higher than 0.35). Local landmarks may be used as
on-route marks; global landmarks may be considered as orienting distant landmarks when their
location anchors the destination (i.e. when they are in proximity of the agent's destination). An
agent's own cognitive map is the community map plus an *activity bone*: the streets around and
between the places the agent knows best. A cognitive map that was never individualised is the
community map alone.

Agents change location along the street network while they walk. One step in the simulation is
equal to 5 minutes (`STEP_DURATION`, 300 s) and the moving rate of the agents is computed considering
that the average pedestrian speed is around 1.42 metres per second. A simulation covers a number of
days (`durationDays`), from a start date that sets the day of the week. The environment components
are not subject to changes across the simulation, although agents may perceive some of the
attributes associated with the environment differently. The geographical layers are projected and
their spatial unit is metre.

# 3. Process overview and scheduling

The ABM is run headless from the command line, or through a REST interface that serves a browser
dashboard. A run is defined by its module, the city, and parameters: each parameter has a module
default, may be set by the city's configuration file (activity tier only), and may be set on the
command line; a value derived from others never overwrites one given on the command line.

At the start of a run, the environment geographical layers are loaded and the environment is
created: the street graph, the buildings and their landmark scores, the barriers and the edges
along them, the regions and their gateways, the community cognitive map. The circuity of the
network is measured (300 node pairs between 200 and 3,000 m apart, routed by A*). At that point the
model is executed for a certain number of jobs, in parallel or sequentially; job *n* uses seed
`seed + n`. For each job the simulation is populated with the agents (see 5. Initialization).

Time is organised in days. The day's expected departures are `departuresPerPersonPerDay` times the number
of agents, spread over the day by a departure share (a density over the 24 hours, with morning,
lunch, evening and night peaks and a weekday, Friday and weekend shape). Each agent at home leaves at
a moment of its own: an exponential clock, drawn for the agent, runs at the rate the departure share
gives the people at home at that time. The demand and who is at home are read every
`releaseAgentsEveryMinutes` (5 minutes, one step); an agent that leaves inside a step walks, in its
first step, for what is left of it. The same holds for every leg: arrivals, the ends of stays and of
rides have their own moment, and what follows is counted from there. The number of departures varies around the expected one.

At each step, for every agent:

- If the agent is waiting at home, it does nothing.
- If the agent has just been released and has no destination:
  1. The agent forms its cognitive map, if it has not yet.
  2. It chooses a destination (submodel 7.1).
  3. Its route choice model for the trip is defined (submodel 7.2).
  4. It formulates the route (a sequence of edges that are supposed to be walked) on the basis of its
     route choice model and cognitive map (submodel 7.3).
- If the agent has reached its destination, it stays there for 15 to 120 minutes (uniformly), and
  then formulates the route home.
- If the agent has reached home, it waits there until it is released again.
- Otherwise, the agent updates its position along the edges it is supposed to walk on the basis of
  the moving rate (submodel 7.4).

For every route walked, the volumes of the edges composing the route are updated, by hour and by
group of agents, and the route is recorded. The number of agents per street segment does not
influence the agents' decision-making processes in the core: volumes are stored for determining the
patterns of the ABM. At the end of each day the day's volumes, trips and summary are written; at the
end of the run the job's results are passed to the main handler.

Agents are stepped in an order drawn from the seed and the agent's ID, so that the same seed gives
the same run on any machine.

# 4. Design concepts

## Basic principles

The model design is rooted in cognitive mapping theories and empirical findings that emerged in the
last decades across cognitive geography, spatial cognition and, more recently, neuropsychology
research (see the papers accompanying the model, for details and references). The meaningful urban
elements represented in people's cognitive map of the environment are said to influence route
choice behaviour, a set of processes that takes place when pedestrians formulate their route
(*prospective planning*), and when they reshape it while walking (*situated planning*). The ABM is an
attempt to enhance how pedestrian dynamics are modelled, as compared to other prevalent models, by
accommodating cognitive maps in the agent behavioural architecture.

In the core, both the prospective planning and situated planning phases take place before the agent
starts walking; however, 2d and 3d visibility, the role of on-route landmarks and how they shape
routes, for instance, are meant to reproduce processes that would normally take place along the
route. The operationalisation of the role of the different urban elements represented in the
agents' cognitive map has been driven by empirical findings for each of the elements discussed,
along with the original definitions of these elements advanced by Kevin Lynch and colleagues.

## Emergence

Pedestrian volumes on the street network, and the characteristics of the routes, emerge from the
agents' individual route choices across the street network of the city. They are not imposed:
nothing in the model sets how many agents walk a street, or how long a route is beyond the
destination it leads to.

## Adaptation

Agents adapt their behaviour on the basis both of their behavioural rules and of the characteristics
of the environment. Element-based agents tend to minimise road costs, while also reshaping their
route on the basis of the structure of the environment in regions, a local landmark that suggests
taking a turn, or the distribution of distant visible landmarks around possible destinations, for
example. While agents tend to behave to some extent on the basis of objectives, some of their
decision-making processes are rather structured following the hierarchical and ergonomic
organisation of the spatial knowledge about the environment.

## Objectives

- All the agents' objective is to reach their destination.
- Agents minimising a road cost try to minimise road distance or cumulative angular change for
  reaching their destination.
- Element-based agents minimise road costs locally, while making use of other navigational cues or
  strategies (landmarks, regions, barriers; see the cityImage delta-ODD).

## Learning

Agents do not learn in the core. Their cognitive map is formed once and does not change across the
run.

## Prediction

Agents do not predict. They plan a route with the costs they perceive, which may differ from the
real ones (see Stochasticity).

## Sensing

Agents know the streets, regions, barriers and landmarks in their cognitive map. They plan their
destination among the nodes they know, and route on the full network.

## Interaction

Agents do not interact in the core. They are not aware of the consequences of their actions.

## Stochasticity

Stochasticity is used to model the release of agents across the day, the choice of a destination
(its length, and the node among the candidates), the route choice model of a trip, the time spent at
a destination, and the perception of road costs: agents are not able to exactly know how long a
road segment is, so every edge cost is multiplied, at every relaxation of the search, by a factor
drawn from a normal distribution with mean 1 and standard deviation `perceptionErrorSD` (0.10).
Every random draw comes from a generator seeded from the model's seed (the agent's own, the
population's, or the release manager's), so that a seed reproduces a run.

## Collectives

There are no collectives in the core.

## Observation

The data used to evaluate the model refer to:

- Volumes of pedestrian agents at the street-segment level, by hour, across the street network of
  the case study. Agents belonging to different scenarios, configurations or groups are
  distinguished to observe how they distribute themselves in different ways.
- The pedestrian agents' routes and trips: origin, destination, departure and arrival time, length,
  the edges walked. These are used to assess the characteristics of the agents' paths across the
  environment, in relation to the routing mechanisms that generated them.
- A summary of each day: agents, trips, metres planned and walked, and the counts of the fallbacks
  the model had to take (e.g. a trip routed on the full network because the agent's known network
  could not connect it).

# 5. Initialization

The number of agents is either set directly or is a share (`percentagePopulationAgent`) of the city's
population. Each agent is given a home node, at a node near a residential building (a uniform draw
over the network when buildings carry no land use), and a work node, at a node near a building used
for work. The cognitive map of each agent is built around these two anchors, within `anchorRadius`
(600 m), and fused with the community cognitive map.

The community cognitive map is built at start-up from the environment and does not change. The
model seed (`seed`, 20260912 by default) initialises every generator; `--seed=-1` uses the clock
instead, for independent replicates.

In all the runs, the parameters that regulate the generic usage of the urban elements do not change
(e.g. weight of distant landmarks visibility and road costs, thresholds, etc.) once the simulation
has started. These are set by default but they can be changed by the user. Furthermore, the speed of
the agents does not change across the simulation. While the street segments' properties (e.g. their
length or angular relationships) or other environment variables do not change as they depend on
fixed geometrical properties, the agents' perception of these costs varies on the basis of
stochastic parameters.

# 6. Input data

The model reads the geographical layers of a city from `src/main/resources/<City>/`, as GeoPackages
named `<City>_<layer>.gpkg`:

- `_edges` and `_nodes`: the street network, with each street's length, class, and region. The class is
  `streetClass`, where the layer has it: there a sidewalk has the class of its road. Otherwise it is the
  edge's own OpenStreetMap `highway` value, and a sidewalk drawn apart from its road is a footway.
- `_buildings` (or `_landmarks`): buildings, with land use and, when computed, landmark scores.
- `_barriers`: water bodies, parks, railways and major roads.
- `_sight_lines`: lines of sight between nodes and global landmarks, when computed.

The layers are built from OpenStreetMap and official data by a Python pipeline
(`pipeline/00_city_preparation.py`) on the cityImage library; each city's
`<City>_provenance.json` records how. No time-series input is used by the core.

# 7. Submodels

## 7.1 Destination choice

An agent released from home chooses a destination among the nodes it knows. It draws the length of
the route it intends to walk uniformly between `minRouteLength` and `maxRouteLength` (900 and
2,700 m), converts it into a straight-line distance by dividing it by the network's circuity factor,
and looks for known nodes at about that distance: a search interval starts at one metre and doubles
until it holds thirty candidates. Each candidate's weight is divided by the number of candidates in
its radial shell, so that the draw does not favour longer distances because more nodes lie there.
Modules replace this submodel with their own (see the activity delta-ODD).

## 7.2 The route choice model of a trip

An agent built with a route choice model of its own (cityImage, empirical) keeps it. Otherwise the
model is sampled for every trip: in the core, a pure minimisation of road distance or of cumulative
angular change, with probability 0.5 each.

## 7.3 Route formulation

Road distance is minimised by Dijkstra's algorithm on the street network, with the perceived cost of
each edge (Stochasticity).

Cumulative angular change is minimised on the same network, with a street walked in one direction
as the state of the search. A turn costs the deflection between the two streets' chords (first
point to last), in degrees; the first street from the origin is free, and a street is never walked
straight back along. Ties go to the shorter route.

Element-based models build a sequence of sub-goals (gateways between regions, barriers, on-route
marks) and route between them with a local heuristic; they are described in the cityImage
delta-ODD. A sequence of sub-goals is walked in order: a sub-goal already passed is skipped, and a
leg that cannot be routed is backtracked.

An individualised agent routes over its own known network. When that network cannot connect the
origin to the destination, the same model is run on the full network, and the trip is counted as
escalated; the shortest path on the full network is the last resort.

## 7.4 Movement

An agent moves along the edges of its route at the moving rate (`STEP_DURATION` x 1.42 m/s, 426 m per
step), carrying the remainder of a step over to the next edge. When it reaches the destination, it
is placed on the destination node.

## 7.5 Network circuity

The circuity factor is measured at start-up rather than set: 300 node pairs between 200 and 3,000 m
apart are drawn with a fixed seed (20260911), routed by A*, and the factor is the sum of the routed
lengths over the sum of the straight lines (e.g. 1.29 for Torino, 1.54 for Melbourne). The fallback
of 1.23 is used only when the measurement is switched off or no pair can be routed.

# References

Grimm, V., Railsback, S. F., Vincenot, C. E., Berger, U., Gallagher, C., DeAngelis, D. L., Edmonds,
B., Ge, J., Giske, J., Groeneveld, J., Johnston, A. S. A., Milles, A., Nabe-Nielsen, J., Polhill,
J. G., Radchuk, V., Rohwäder, M.-S., Stillman, R. A., Thiele, J. C., and Ayllón, D. (2020). The ODD
protocol for describing agent-based and other simulation models: A second update to improve
clarity, replication, and structural realism. *Journal of Artificial Societies and Social
Simulation*, 23(2):7.

Filomena, G., Kirsch, L., Schwering, A., and Verstegen, J. A. (2022). Empirical characterisation of
agents' spatial behaviour in pedestrian movement simulation. *Journal of Environmental Psychology*,
82:101807.

Filomena, G., Manley, E., and Verstegen, J. A. (2020). Perception of urban subdivisions in
pedestrian movement simulation. *PLoS ONE*, 15(12):e0244099.

Filomena, G. and Verstegen, J. A. (2021). Modelling the effect of landmarks on pedestrian dynamics
in urban environments. *Computers, Environment and Urban Systems*, 86:101573.

Lynch, K. (1960). *The Image of the City*. MIT Press, Cambridge, MA.
