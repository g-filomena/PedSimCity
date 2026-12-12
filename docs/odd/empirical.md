---
title: "The ODD of PedSimCity: empirical (delta)"
author: "Gabriele Filomena, Department of Geography and Planning, University of Liverpool"
---

This is a delta-ODD (Grimm et al., 2020): it describes only what the empirical module adds to or
changes in the core of PedSimCity (`core.md`). The urban elements and the route choice mechanisms the
agents draw on are those of the cityImage module (`cityimage.md`, submodels 7.1-7.7).

# 1. Purpose and patterns

In the empirical module the urban elements are all included in the agents' cognitive map, but not
necessarily used. The role of such elements and their interaction, also in combination with the
road costs, is calibrated on the basis of empirical data collected through a qualitative study on
walking and route choice behaviour. This module addresses the following research question:

- To what degree does the incorporation of empirical data into an ABM for pedestrian movement
  simulation produce different and more plausible meso-level patterns (distribution of pedestrians)
  compared to an uninformed model? Is the data collection effort justified?

The empirical ABM contains three configurations. In the first one, the *null configuration*, the
interaction between urban elements and road costs across the route formulation process is regulated
by parameters whose values are drawn from uniform distributions. The parameter values of an agent in
the *homogeneous configuration* are obtained from distributions built on the attributes observed in
the sample of the empirical study. Finally, in the *heterogeneous configuration*, agent typologies
are derived from clusters built from the attributes observed in the sample. The parameter values of
an agent are obtained from distributions built on the attributes of the corresponding cluster of
individuals. For details, see Filomena et al. (2022).

The patterns are the meso-level ones of the core: the distribution of pedestrian agents across the
street network, compared between configurations and groups.

# 2. Entities, state variables, and scales

The empirical module includes an agent entity featured by the variables of the core and further
properties (*EmpiricalAgentProperties*), and an *EmpiricalAgentsGroup* entity to which agents belong
(Table 6). These groups are the agent typologies described above. Like the agents of the cityImage
module, an empirical agent has no home, no work and no day: it walks a list of OD pairs.

**Table 6.** The *EmpiricalAgentsGroup* entity and its variables.

| Variable | Description |
|---|---|
| groupName | The group (cluster), the whole population, or the null group |
| share | The group's portion of the study sample, and so of the agent population |
| probabilityUsingElements, probabilityNotUsingElements | Probability of using urban elements, or only minimising a road cost (*p_e*, *p_c*), with standard deviations |
| probabilityRoadDistance, probabilityAngularChange | Probability of minimising road distance or angular change, when only minimising (*p_d*, *p_a*) |
| probabilityLocalRoadDistance, probabilityLocalAngularChange | Probability of each local minimisation heuristic (*p_ld*, *p_la*) |
| probabilityRegionBasedNavigation | Probability of using regions (*p_r*) |
| probabilityLocalLandmarks | Probability of using on-route marks (*p_o*) |
| probabilityBarrierSubGoals | Probability of using barrier sub-goals (*p_b*) |
| probabilityDistantLandmarks | Probability of using distant landmarks (*p_g*) |
| naturalBarriers, severingBarriers | Preference for natural barriers and aversion to severing barriers (*μ_n*, *σ_n*, *μ_s*, *σ_s*) |

Each of these probabilities is stored with its standard deviation; an agent's own values are drawn
from the corresponding distributions when it is created.

# 3. Process overview and scheduling

The module initiates the three configurations, with a certain number of agents; they correspond to
the number of individuals in the empirical study sample. While in the cityImage module the agents do
not change their route choice behaviour, here they do: every time the agent formulates a path, it
may be using a different set of elements and road attributes. At each step, as in the core, with
one more step before the route is formulated: on the basis of the agent parameter values
(representing likelihoods of adopting a specific behaviour), the route choice behaviour of the agent
for the trip is shaped (e.g. reliance on different urban elements or road costs is activated or
not; submodel 7.1).

Like the cityImage agents, the empirical agents plan with the community cognitive map and route on
the full street network.

# 4. Design concepts

## Objectives

Empirical-based agents are characterised by a mixture of the objectives of the cityImage agents.

## Stochasticity

Besides the stochasticity of the core, the definition of the route choice behaviour of the agent is
structured hierarchically through the prospective and situated planning phases. It entails
different steps, regulated by stochastic discrete parameters (submodel 7.1). Furthermore,
stochastic preference parameters direct the perception of the costs of street segments located
near barriers.

## Collectives

In the heterogeneous configuration, agents belong to different groups. However, agents are not aware
they may belong to different groups.

# 5. Initialization

Three configurations: the null group, the whole population (homogeneous), and the clusters
(heterogeneous); 301 agents, as many as the individuals in the sample of the empirical study, each
completing 3 trips, over 10 runs, in Münster. The population is divided among the clusters by their
share.

The OD pairs are drawn at random, or weighted by the land use of the buildings around the nodes
(`usingDMA`): 30% of the destinations at a node used for work, 46% at one used for visits, and 24%
anywhere. In the null configuration, the agents are initialised with parameters drawn from uniform
distributions between the minimum and maximum values. In the other two, the agents are initialised
with average and standard deviation values so as to derive a distribution of values that would
regulate the usage of different navigational strategies. While the distributions are created on the
basis of empirical data and their initialisation does not change, the resulting behavioural
characteristics of the agents may change across a single run.

# 6. Input data

Besides the layers of the core and the landmark, region and barrier layers of the cityImage module,
the attributes of the clusters derived from the empirical study (`Muenster_clusters.csv`). These
refer to the behaviour of the subjects and the attributes used to summarise and describe their route
choice behaviour: for each cluster, its share of the sample and the mean and standard deviation of
each variable of Table 6. This data is used to create agent typologies in the heterogeneous
configuration and to inform the agent population in the homogeneous configuration.

# 7. Submodels

## 7.1 The route choice model of a trip

The definition of the route choice behaviour of the agent is structured hierarchically through the
prospective and situated planning phases:

1. Cost minimisation only (*p_c*) vs usage of urban elements (*p_e*). If an agent chooses to only
   minimise costs the other steps are not considered; a global minimisation heuristic is instead
   picked (*p_d* vs *p_a*). If the agent decides to make use of the urban elements, the next steps are
   considered.
2. Usage of regions (*p_r*), or not; the sequence of regions is however generated only when the
   origin and the destination are at least `regionNavActivationThreshold` metres away from each
   other.
3. Choice of the local minimisation heuristic to adopt: road distance or cumulative angular change
   (*p_ld* vs *p_la*).
4. Usage of sub-goals: on-route marks (*p_o*), barrier sub-goals (*p_b*), or none.
5. Usage of distant landmarks (*p_g*), or not.

Where *p_e* and *p_c* are complementary and sum to 1.0, as well as *p_d* and *p_a*, and *p_ld* and
*p_la*. The sum of all values of the urban element parameters (*p_r*, *p_o*, *p_b*, *p_g*) may be
higher than 1.0 to account for a possible simultaneous usage of the urban elements, but each of them
sums to 1.0 with its corresponding complementary parameter value (e.g. using regions vs not using
regions).

In summary, an agent firstly "decides" whether to use only minimisation approaches based on road
costs or resort to urban elements. In the latter case, a further decision is taken as regards the
elaboration of a sequence of regions. Afterwards, a local minimisation heuristic is chosen. In the
situated planning phase, the complexity of the environment comes into play: the agent may segment the
route in further chunks by identifying sub-goals such as on-route marks or barrier sub-goals.
Finally, the fine choice of certain roads, while influenced by the local heuristic adopted by the
agent, can be shaped by the need to keep in sight distant landmarks towards the destination, a
preference for roads that extend along natural barriers, or an aversion to roads adjacent to
severing barriers. As a result, the final route could range from a purely cost-based route to a path
emerging from the perception and usage of several urban elements.

## 7.2 Perceived cost near barriers

The perceived cost *i_e* of a street segment *e* is modelled as:

*i_e = cost_e · Z_d*, with *Z_d = min(N(μ_n, σ_n), 1.0)* if *e* lies along or within a natural
barrier, *Z_d = max(N(μ_s, σ_s), 1.0)* if *e* is, crosses, or lies along a severing barrier, and
*Z_d = N(1.0, 0.10)* in any other case

where *cost_e* is the actual cost (e.g. road distance) of the segment, and *μ* and *σ* are the
agent's own values, drawn from its group's.

# References

Filomena, G., Kirsch, L., Schwering, A., and Verstegen, J. A. (2022). Empirical characterisation of
agents' spatial behaviour in pedestrian movement simulation. *Journal of Environmental Psychology*,
82:101807.

Grimm, V. et al. (2020). The ODD protocol for describing agent-based and other simulation models: A
second update to improve clarity, replication, and structural realism. *Journal of Artificial
Societies and Social Simulation*, 23(2):7.
