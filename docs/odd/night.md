---
title: "The ODD of PedSimCity: night (delta)"
author: "Gabriele Filomena, Department of Geography and Planning, University of Liverpool"
---

This is a delta-ODD (Grimm et al., 2020): it describes only what the night module adds to or changes
in the activity module (`activity.md`), itself a delta of the core (`core.md`). Elements not
mentioned here are as in those two.

# 1. Purpose and patterns

The purpose of the night module is to simulate how darkness changes where people walk in a city, and
whether it changes it differently for women and for men. After dark, a street costs an agent more to
walk the darker it takes it to be, the more it lies in a park or along water, the more enclosed it
is, and the emptier it is; how much each of these weighs differs between *vulnerable* agents (women)
and the others. The same cost decides whether a trip after dark is walked at all, which route it
takes, and how the route is revised on the way.

The module addresses the following questions:

- How much do the lighting of the streets, parks and water, enclosure and the presence of others
  change the routes walked after dark, and the trips walked at all?
- Do they change them differently for women and for men, and where in the city?

The protocol of its calibration and validation against observed presence is
`src/main/java/pedsim/night/CALIBRATION_VALIDATION.md`.

## Patterns

Besides the patterns of the activity module:

- The change in women's share of pedestrian volume from daylight to darkness, across the city and by
  street.
- The share of metres walked after dark on streets below 5 and 10 lux, and in parks or along water,
  for women and for men.
- In the controlled experiment (submodel 7.7), the difference between the two members of each pair.

# 2. Entities, state variables, and scales

The agent of this module (*NightAgent*) is an activity agent (Table 7 of `activity.md`) with the
variables of Table 10.

**Table 10.** The *NightAgent* variables.

| Variable | Description |
|---|---|
| vulnerable | Whether the agent is vulnerable: in this module, women |
| reassuranceLux | The illuminance above which a street no longer worries the agent, drawn per agent uniformly in [`minReassuranceLux`, `maxReassuranceLux`] (8.9-26 lux) |
| seenEdges | The streets the agent has seen on the current trip |
| twin | In the controlled experiment, the agent's twin |

The environment adds, for each street segment:

- *Illuminance*: the mean (`mean_lux`) and minimum (`min_lux`) horizontal illuminance along the
  segment, from a model of the city's street lamps, and the illuminance in each direction of travel.
- *Park and water*: whether the segment lies within a park or along water.
- *Enclosure*: from the smallest isovist along the segment (the area visible from it, cast against
  building footprints).
- *Eyes on the street*: the venues open along the segment at each hour (shops, cafés, restaurants,
  bars), placed on the nearest street within 25 m.

**Table 11.** The weights of the night cost (`NightPars`), for vulnerable and non-vulnerable agents.
No source sets them; the ratio of 2:1 stands for the ratio of women's to men's fear of walking alone
after dark.

| Term | Vulnerable | Non-vulnerable |
|---|---|---|
| darkness | 1.0 | 0.5 |
| park or water | 1.0 | 0.5 |
| enclosure | 1.0 | 0.5 |
| empty street | 1.0 | 0.5 |

# 3. Process overview and scheduling

As in the activity module, with three changes after dark:

1. Before a leg is walked, its route is planned with the night cost (submodel 7.2), and whether the
   leg is walked at all is decided on that cost (submodel 7.4).
2. A park or waterside destination is refused after dark, and another drawn.
3. While walking, arriving at a street it did not know, the agent sees the street's real lighting
   and whether it is busy. If the street is darker than assumed, it re-plans from where it stands to
   its destination, and takes the new route only if it is cheaper than finishing the old one at the
   costs it now believes (submodel 7.5). On a street that is unlit for it and not busy, it walks
   faster (submodel 7.6).

Night agents are not individualised: their known network (home region, work region and the
community network) decides whose lighting they plan with as measured, not which streets they can
use; they route over the whole network.

# 4. Design concepts

## Basic principles

What a street costs after dark is a single function, and nothing is forbidden. The function prices
the plan made before setting off, the re-plan made on the way and the decision whether to walk at
all, so the three cannot disagree about what darkness is worth. Darkness reassures less the darker it
is, with a plateau: above the agent's reassurance level, more light changes nothing (Portnov et
al., 2024). A busy street costs neither darkness nor emptiness (Ferraro, 1995). Low prospect is
what makes a place feel unsafe after dark (Fisher and Nasar, 1992), and venues give a street people
with a reason to be there and to watch it (Jacobs, 1961).

## Adaptation

Agents revise their route on the way, when a street turns out darker than they assumed, and walk
faster on a street that is dark and empty.

## Objectives

Besides the objectives of the activity module, after dark an agent minimises the night cost of its
route.

## Prediction

An agent plans with what it believes: the measured lighting of the streets it knows and of those it
has already seen on the trip, and the expected darkness of their class for the others.

## Sensing

On arriving at a street, an agent sees its real lighting and whether it is busy: busy is at least the
20th percentile of agents among the occupied streets (`crowdednessPercentile`).

## Interaction

Agents interact indirectly: the number of agents on a street makes it busy for the others.

## Stochasticity

Besides the stochasticity of the activity module, the reassurance level of each agent.

## Collectives

Vulnerable and non-vulnerable agents; agents are not aware of them.

## Observation

Besides the observations of the activity module, per trip after dark: the mean illuminance of the
route, the metres below 5 and 10 lux and in parks or along water; in the controlled experiment, the
paired comparison of each pair of twins.

# 5. Initialization

As in the activity module. An agent's vulnerability is its sex (women are vulnerable); its
reassurance level is drawn at creation.

In the controlled experiment (`enableLightABTesting`), the population is a number of pairs
(`abTestPairs`): a twin pair is one person who is vulnerable and one who is not. The second twin is
given the first's home, workplace, persona, sex, speed, commute mode and reassurance level, and the
two share their random streams (one for the day, one for route searches), so that at equal weights
they live the same day; with the weights on, they part only where the weights make them. Pairs are
released only when it is dark.

# 6. Input data

Besides the inputs of the activity module:

- `_edges_illuminated_continuous`: the illuminance of each street segment (mean and minimum), from a
  model of the city's street lamps (positions, heights, power), and
  `_directional_lighting_lookup`: the illuminance in each direction of travel.
- `_street_isovists`: the smallest isovist area along each segment.
- The barriers layer, for parks and water.
- The points of interest, for the venues and their opening windows.

A city without a lighting layer falls back on OpenStreetMap's `lit` tag.

# 7. Submodels

## 7.1 Darkness as perceived by an agent

The darkness of a street with illuminance *E* (lux), for an agent with reassurance level *R*, is

*darkness(E, R) = 1 − ln(1 + E) / ln(1 + R)*, for *E* < *R*, and 0 above,

1 at 0 lux and falling concavely to 0 at *R*. The illuminance of a street is its mean illuminance in
the direction of travel. A street is *unlit* for an agent when its mean illuminance is below the
agent's reassurance level, or its minimum is below `darkSpotLuxThreshold` (5 lux), so that a street
lit at both ends and dark in the middle is seen as such.

## 7.2 The cost of a street after dark

*cost = length · (1 + w_d · darkness) · (1 + w_p) · (1 + w_e · enclosure) · (1 + w_s · (1 − eyes))*

with the park term only on park or waterside streets, the weights by vulnerability (Table 11), and:

- *enclosure*: 0 for a street whose smallest isovist is at least `enclosedAreaM2` (5,000 m²), rising
  linearly to 1 as that area falls to nothing;
- *eyes*: *1 − exp(−density / 2)*, *density* being the venues open along the street per 100 m (the
  street's length floored at 50 m), at the hour.

A busy street costs neither darkness nor emptiness. The cost is multiplied by the perception error of
the core.

## 7.3 Beliefs

For a street it knows, or has already seen on this trip, an agent uses the darkness of its measured
illuminance. For any other, it uses the *expected darkness* of the street's class (its OpenStreetMap
`highway` value): the length-weighted mean darkness of the city's streets of that class, the same
for every agent. The venues open along a street are known to every agent.

## 7.4 Whether a leg after dark is walked

The walking probability of a leg after dark (`activity.md`, 7.9) is read at the leg's perceived
length: its metres times the night cost per metre of its planned route. A dark, empty route is
therefore less likely to be walked than a lit, busy one of the same length.

## 7.5 Re-planning

When the street an agent arrives at is darker than it assumed, the agent re-plans from where it
stands to its destination (A*, with the costs it now believes), and takes the new route only if it is
cheaper than finishing the old one at those costs. A street seen once cannot surprise again, so every
re-plan strictly lowers the remaining cost, and there is nothing to cap.

## 7.6 Walking faster

On a street that is unlit for it and not busy, an agent walks faster, by `SPEED_INCREMENT_FACTOR`
(20%) of the moving rate.

## 7.7 The controlled experiment

The twins of a pair (Section 5) differ only in vulnerability. Comparing them, on the legs both make
between the same two places, gives the effect of the weights on routes, metres below 5 and 10 lux,
metres in parks or along water, and legs walked, free of the differences between the populations of
women and men. At equal weights every leg of the two must be matched, on the same streets.

# References

Ferraro, K. F. (1995). *Fear of Crime: Interpreting Victimization Risk*. SUNY Press, Albany, NY.

Fisher, B. S. and Nasar, J. L. (1992). Fear of crime in relation to three exterior site features:
Prospect, refuge, and escape. *Environment and Behavior*, 24(1):35-65.

Grimm, V. et al. (2020). The ODD protocol for describing agent-based and other simulation models: A
second update to improve clarity, replication, and structural realism. *Journal of Artificial
Societies and Social Simulation*, 23(2):7.

Jacobs, J. (1961). *The Death and Life of Great American Cities*. Random House, New York.

Portnov, B. A., Fotios, S., Saad, R., and Kliger, D. (2024). Establishing optimal illuminance for
pedestrian reassurance using segmented regression. *Lighting Research & Technology*, 56(3):260-273.
