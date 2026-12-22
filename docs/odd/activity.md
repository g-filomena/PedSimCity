---
title: "The ODD of PedSimCity: activity (delta)"
author: "Gabriele Filomena, Department of Geography and Planning, University of Liverpool"
---

This is a delta-ODD (Grimm et al., 2020): it describes only what the activity module adds to or
changes in the core of PedSimCity (`core.md`). Elements not mentioned here are as in the core. The
night module builds on this one (`night.md`).

# 1. Purpose and patterns

The purpose of the activity module is to simulate a day of a city's pedestrians: who goes out, when,
where to and by what means, and which streets the walked trips use. It does so in layers, each of
which answerable to its own data, so that when a pattern comes out wrong there is a place to look:

1. *Population*: who the agents are, from the census (age group, occupation, sex, home).
2. *Activity programme*: what an agent does in a day: work or study, and discretionary activities.
3. *Location choice*: where each activity takes place, by attraction against distance, and habit.
4. *Mode choice*: whether each trip is walked, made by public transport, by car, or not seen on the
   street.
5. *Route choice*: which streets the walked trips use (core).

Distance is never an input: it is a consequence of where the activities are, and it enters only as
a cost, in layers 3 and 4. The trip-length distribution, the metres walked per person and the share
of walked commutes are outputs of the model, checked against survey data rather than imposed.

## Patterns

Besides the patterns of the core:

- Pedestrian volumes per street segment and hour, and their spatial and diurnal shape against
  observed presence (e.g. mobile-network data, which validate shape, not pedestrian volumes).
- The share of commutes walked, against the census (ISTAT's commuting matrix for Turin: 16.3% of
  workers and 38.0% of students commuting within the city).
- Trips per person per day and metres walked per person per day, against travel surveys (ISFORT).

# 2. Entities, state variables, and scales

The agent of this module (*ActivityAgent*) is a resident or a visitor with a day to live. Besides the
variables of the core agent (Table 1 of `core.md`), it carries those of Table 7.

**Table 7.** The *ActivityAgent* variables.

| Variable | Description |
|---|---|
| persona | The agent's type: worker, student, retiree, flex (adults who are none of these), or tourist |
| female | The agent's sex, drawn from its home zone |
| homeZone | The census section the agent lives in |
| workNode | For workers and students, the workplace or place of study |
| walksToWork | Whether the agent walks its commute; decided once, by the commute's length |
| commuteMode | How a commute that is not walked is made: public transport, car, or off the street |
| carPark | For car commuters into the limited-traffic zone, the car park allocated to them |
| speedFactor | The agent's walking speed relative to 1.42 m/s, by persona (e.g. 1.05 workers, 0.75 retirees) |
| agenda | The discretionary activities the agent intends to carry out on the current trip chain |
| familiarPlaces | The places the agent remembers, with the number of visits to each (at most 25) |
| resident | Whether the agent lives in the city, or is an inbound commuter or a tourist |

**Table 8.** Personas.

| Persona | Mandatory activity | Start window | Stay | Preferred discretionary purposes |
|---|---|---|---|---|
| worker | work, Monday to Friday | 06:30-10:30 | 6-9 h | dining, shopping, leisure |
| student | education, Monday to Friday | 07:30-09:30 | 5-7 h | leisure, nightlife, dining |
| retiree | none | | | shopping, errands, stroll |
| flex | none | | | shopping, leisure, dining |
| tourist | none | | | sightseeing, dining, nightlife |

**Table 9.** Purposes of an activity, with their opening window and stay.

| Purpose | Open | Mean stay (min) |
|---|---|---|
| work | all day | 420 |
| education | all day | 330 |
| shopping | 08-20 | 35 |
| errands | 08-18 | 20 |
| dining | 11-23 | 75 |
| nightlife | 18-02 | 100 |
| leisure | 07-23 | 60 |
| stroll | all day | 30 |
| sightseeing | 09-19 | 50 |

The environment adds:

- *Census sections* (*CensusZone*): residents, and per section the shares of workers, students,
  retirees and women among the adults; the population is drawn from them.
- *Attraction* per node and purpose: points of interest and building uses classified by purpose,
  claimed by the nodes within `poiClaimRadius` (300 m); for work, the employees of each census
  section, split over the nodes the section claims.
- *Public transport stops*, with their weekday departures; *car parks* with their capacity, and the
  *limited-traffic zone* (ZTL).
- For non-residents: *inbound commuting* flows, *accommodation* for tourists, and *sights*.

A simulated day starts at midnight of a date; the date sets the day of the week and, for the city's
latitude and longitude, sunrise and sunset (*darkness*, submodel 7.11).

# 3. Process overview and scheduling

Once per simulated day, before the first step (submodel 7.4):

1. The weather of the day is drawn (rainy with probability 0.25).
2. Every worker and student who attends on that day, has a workplace, and walks to it (or reaches it
   by another mode that puts it on the street) is given a departure time inside its persona's start
   window.
3. The day's budget of trips is `tripsPerPersonPerDay` (2.04) times the number of residents; the legs
   the commutes account for are subtracted, and the rest is bought as discretionary trip chains,
   dividing by the length of chain the realised persona mix produces.
4. The departure profile of the day is built from the personas' windows, the purposes' opening
   hours and the realised persona mix (submodel 7.5).

The agents due to commute leave at their own minute, unconditionally; the discretionary departures
are drawn agent by agent among those at home (core, 3. Process overview), at a rate weighted by their
persona.

An agent released for a discretionary chain composes its agenda (submodel 7.6) and visits its
activities in turn: home, then one or more activities, then home. For each leg the agent chooses a
destination (submodel 7.7), decides how to make the leg (submodel 7.9), and, if the leg is walked,
formulates the route (core) and walks it. At each destination it stays for a duration drawn from the
purpose's stay distribution, then starts the next leg, or goes home when the agenda is empty or
nothing on it is open. A commuter goes to work, stays the persona's working hours, may break for
lunch (submodel 7.10), may carry out activities after work, and goes home.

A leg not walked takes the agent *away* from the street for the duration of the ride; it reappears at
the destination, or at the stop or car park from which it walks the rest. The way back is made by
the mode of the way out.

The volumes of each street are recorded by hour, by group, and split between daylight and darkness.

# 4. Design concepts

## Basic principles

The structure follows activity-based travel demand modelling: travel is derived from the activities
people carry out, so where and when people walk follows from who they are and what they do. Each
layer is kept answerable to its own data, and distance enters only as a cost.

## Objectives

Each agent's objective is to carry out its day: to reach its workplace or place of study, if any, and
the activities on its agenda while they are open, and to come back home.

## Adaptation

Agents choose destinations by their attraction against distance and their own habit, and decide per
leg whether to walk by the leg's length. A purpose that has closed by the time the agent gets to it is
dropped from the agenda.

## Learning

Agents remember the places they visit: each visit adds to the place's count, and a known place is
more likely to be chosen again (submodel 7.8).

## Sensing

Agents know the attraction of every node within the choice-set radius, the distance to it, and
whether they have visited it; they know their own commute.

## Interaction

Agents do not interact. Car parks are allocated once, before the run, against their capacity.

## Stochasticity

Besides the stochasticity of the core: the population's attributes (persona, sex, home, workplace,
commute mode), the weather of the day, the commuters' departure times, the discretionary releases,
the agenda, the destination among the alternatives of the choice set, the mode of each leg, and the
stays. Every draw comes from a generator seeded from the model's seed.

## Collectives

Personas group agents with the same mandatory activity, windows and preferences; agents are not
aware of them.

## Observation

Besides the observations of the core: per trip, its leg role (walked, or the walk to or from a stop
or a car park), purpose, mode and timing; per day, the walked share of commutes against the census
figures, the legs and metres per person, and the count of the day's discretionary chains.

# 5. Initialization

The number of agents is a share (`percentagePopulationAgent`) of the census residents, or is set
directly. Each agent is drawn from a census section with probability proportional to its residents,
and placed at a node of that section. Its persona and its sex are drawn from the section's shares of
workers, students, retirees and flex adults, and of women. Workers are given a workplace by a gravity
model on employment (submodel 7.2), students a place of study, and the commute mode is decided
(submodel 7.3). Car parks are allocated to the car commuters into the ZTL once, in a seeded shuffled
order, at the scale of the run; a resident with none goes by public transport or is not seen on the
street. The agent's cognitive map is anchored on home and work, or, for agents without a workplace,
on plausible destinations of the persona's two most preferred purposes.

After the residents, the non-residents are added, so that the residents' random streams are the same
with or without them:

- *Inbound commuters*: from the census commuting matrix, those whose journey reaches the street
  (by train to a station, by public transport to a stop, or by car into the ZTL with a space).
- *Tourists*: from the nights spent in the city in the month of the simulated date, placed in
  accommodation in proportion to its beds.

City-specific values are read from `<City>.properties` (e.g. Turin's persona shares, walk shares,
transit and car shares, tourist nights by month, time zone); they never set a model switch.

# 6. Input data

Besides the layers of the core, under `src/main/resources/<City>/`:

- `_censusData`: census sections with residents and the shares of workers, students, retirees and
  women among the adults (ISTAT 2021 permanent census, for Turin).
- `_POIs`, and the land use of buildings: classified by purpose for attraction.
- `_employment`: employees per census section (ISTAT 2011 industry census, for Turin).
- `_transit_stops`, `_rail_stations`, `_rail_reach`: public transport stops with weekday departures
  (from the GTFS feed) and the stations reachable by rail.
- `_parking`, `_restricted_zone_nodes`: car parks with capacity, and the nodes inside the ZTL.
- `_inbound_commuters`: commuting flows into the city (ISTAT 2011 commuting matrix, for Turin).
- `_accommodation`, `_sights`: beds by type of accommodation, and sights with their visitors.

# 7. Submodels

## 7.1 Population

A persona is drawn from the home section's shares (*worker*: employed people aged 15-64; *student*:
the 15-24 age band; *retiree*: 65 and over; *flex*: the rest of the adults). The sex is drawn from the
section's share of women among the adults. Where the census lacks the columns, the module's default
shares are used.

## 7.2 Workplace and place of study

A workplace is drawn among the nodes with employment, with probability proportional to
*E_j / d_ij^β*, where *E_j* is the employment at node *j*, *d_ij* the distance from home, and *β* the
distance decay (`workplaceDistanceDecay`, 1.0). A place of study is drawn among the nodes with
education attraction with *β* = `educationDistanceDecay` (1.5). Neither is bounded by a maximum
distance: what stops a long commute from being walked is the commute mode.

## 7.3 Commute mode

Whether an agent walks its commute is decided once, by a draw against a walking probability that
falls with the commute's length:

*P(walk | d) = 1 / (1 + exp(k · (d − d_50)))*

with *d_50* = 800 m and *k* = 0.0015 for workers, and *d_50* = 1,200 m and *k* = 0.0019 for students.
A commute not walked is made by public transport with probability `transitShareWorker` (0.339, Turin)
or `transitShareStudent` (0.534); otherwise by car with probability `carShareWorker` (0.79) or
`carShareStudent` (0.83), and the car puts the agent on the street only when the workplace is in the
ZTL and a car park with a space is within `carParkRadiusMetres` (800 m). Otherwise the agent is not
seen on the street.

## 7.4 Travel demand of a day

The day's trips are `tripsPerPersonPerDay` (2.04, ISFORT's 2.53 trips a day for the mobile 80.8% of
the population) times the residents, at every mode. The legs of the day's commutes are subtracted;
the rest is divided by the mean length of a discretionary chain, which the realised persona mix
produces, into the day's discretionary chains. On a rainy day the releases are reduced
(`rainReleaseMultiplier`, 0.75) and the discretionary activities further
(`rainDiscretionaryMultiplier`, 0.6).

## 7.5 Departure profile

The discretionary departures of the day are spread over the release events by a profile built from
the purposes' opening windows weighted by the realised persona mix and its preferences; it is a
density over the day, integrated over the interval between release events. The commutes are not
part of it: they are generated (Section 3).

## 7.6 Agenda

When released for a discretionary chain, an agent draws its first activity's purpose from its
persona's preferences (Table 8, or the city's values), a second activity with probability
`secondActivityProbability` (0.40); after work, an activity with probability
`postWorkActivityProbability` (0.45) and a second with `secondPostWorkActivityProbability` (0.15).
Purposes are checked against their opening window when the agent gets to them.

## 7.7 Destination choice

A destination for a purpose is chosen among `choiceSetSize` (60) alternatives drawn uniformly from
the nodes within `choiceSetRadiusMetres` (3,000 m) that hold something for the purpose (all nodes in
reach only when none does), by a multinomial logit on the utility:

*U(j) = sizeWeight · ln(A_j) − distanceWeight · m_j + habitWeight · K_j*

where *A_j* is the attraction of node *j* for the purpose, *m_j* the walked distance to it (the
straight line times the network's circuity), and *K_j* whether the agent knows the place. Weights:
1.0, 0.0012 per metre, 1.5. Because the alternatives are sampled uniformly, the sampling correction is
the same for every alternative and cancels.

## 7.8 Habit

The agent remembers the places it visits, by purpose, with the number of visits to each; the set of
familiar places is capped at 25, the least visited replaced (Alessandretti et al., 2018). With
destination choice (the default), habit enters the choice through *K_j* (7.7). With destination
choice switched off (`useDestinationChoice`), the agent first decides whether to return to a known
place or explore: it returns with probability *P_ret = 1 − ρ · S^(−γ)*, *S* being the number of
places it knows, *ρ* = 0.60 and *γ* = 0.21 (Song et al., 2010), picking a known place in proportion
to its past visits; otherwise it draws a destination as in the core (`core.md`, 7.1).

## 7.9 Mode of each leg

Each discretionary leg, once its destination is known, is walked with probability

*P(walk | d) = 1 / (1 + exp(k · (d − d_50)))*

with *d_50* = 1,500 m and *k* = 0.00084 (the slope of the English National Travel Survey's walking
share by trip length, NTS0308, with the half-distance moved towards the Italian level). A leg not
walked goes by public transport with probability `transitShareDiscretionary` (0.339), when stops
within `transitAccessRadiusMetres` (500 m) serve both ends; otherwise by car with probability 0.79
into the ZTL, from a car park within 800 m; otherwise it is not seen on the street. A ride takes half
the headway of the stop plus the distance (times circuity) at `transitSpeedKmh` (15 km/h); there are
no vehicles. The commute does not cross this submodel: its mode was settled once (7.3).

## 7.10 Lunch

On a working day that spans it, a worker goes out to lunch at a dining destination near the workplace
with probability `lunchOutShareWorker` (0.14, Turin), goes home with `lunchHomeShareWorker` (0.50) if
a break of 60-90 minutes leaves at least 20 minutes at home after the commute there and back, and
otherwise eats at work.

## 7.11 Darkness

Whether it is dark is computed for the date and the city's position (measured from the street
network) from sunrise and sunset, with the sun's centre 0.833 degrees below the horizon, the
equation of time and the city's time zone. A city without a usable position falls back to a fixed
window, 06:00-20:00. The activity module does not act on darkness; it records volumes by daylight and
darkness, and the night module acts on it.

## 7.12 Tourists

A tourist leaves its accommodation between 09:00 and 10:30, visits sights within 8 km chosen by their
visitors, has lunch between 12:30 and 13:30, returns between 16:30 and 18:30, and goes out again in the
evening (19:30-20:30) for dinner, and for nightlife with probability 0.3. These values are
assumptions.

# References

Alessandretti, L., Sapiezynski, P., Sekara, V., Lehmann, S., and Baronchelli, A. (2018). Evidence for
a conserved quantity in human mobility. *Nature Human Behaviour*, 2(7):485-491.

Grimm, V. et al. (2020). The ODD protocol for describing agent-based and other simulation models: A
second update to improve clarity, replication, and structural realism. *Journal of Artificial
Societies and Social Simulation*, 23(2):7.

Song, C., Koren, T., Wang, P., and Barabási, A.-L. (2010). Modelling the scaling properties of human
mobility. *Nature Physics*, 6(10):818-823.
