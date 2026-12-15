# Learning on Barcelona: sensitivity, calibration and validation protocol

Fixed before any run of the calibration design is scored. A change after scoring starts is recorded
at the end with its date and reason.

**Runs on gdsl1.** Each stage is one experiment, `~/runs/Learning/<date>_barcelona-<stage>/`, with `data/` (one file per run),
`logs/`, `results/` and a `RUN.md`; the layout dates from 14 Dec 2026. The code trees the stages
ran from, named `~/checkouts/<name>` below, were deleted then: each is identified by the commit
the text gives for it.

## Stages and their names

Two phases, as in the cityImage and night protocols: **calibration** - Variability, Sensitivity,
Calibration - and **validation**. Runs and scripts: `gdsl1:~/runs/Learning/2026-11-13_barcelona-sensitivity/logs/`,
`~/runs/Learning/2026-11-27_barcelona-sensitivity-lhs/logs/` and `~/runs/Learning/2026-11-30_barcelona-calibration/logs/`; `analysis/validation/Barcelona/learning_morris.py`,
`learning_lhs.py` and `learning_routes.py`. Each stage's files are copied, verbatim, to
`analysis/validation/Barcelona/stages/<stage>/` and its outputs, once scored, to `results/<stage>/`.

| | design | runs | decides |
|---|---|---|---|
| Variability | the base point on five seeds (inside the Sensitivity design) | 5 | the seed SD each effect is read against |
| Sensitivity | Morris, 9 unsourced parameters, 10 trajectories at one seed, plus 2 null runs (`learningEnabled=false`) | 107 | which parameters act (`mu* x 2/3` over the seed SD above about 2, with a stable sign) |
| Sensitivity, second part | Latin hypercube over the five parameters that act, 40 points x 2 seeds, plus the base on 3 seeds (the first Calibration design, moved here on 30 Nov) | 83 | how the outcomes respond to the five together |
| Calibration | Latin hypercube over `uncertaintyPremium` and `consolidatedShare`, 20 points x 2 seeds, plus its base on 3 seeds (from 30 Nov) | 43 | the plausible region against the route target |
| Validation | two points, `consolidatedShare` 0.3 and 0.7, each at the best `uncertaintyPremium`; 240 days, snapshots at days 60, 150 and 240 | 5 per point | which of the two grows newcomers' knowledge as Beguin and Leiva Romero (1996) observed |

Every run: Barcelona, 40 learners with shadows, 120 days, `knowledgeLevels=0,800`, `FLEX`, no
habit, familiarity planning, aware destinations, `perceptionErrorSD` 0.10.

## Outcomes

From the day log (`learning_morris.py`): growth of the known network beyond the community's for
newcomers and for 800 m residents; integrator minus imprecise growth; retention; familiarity of the
learner's route and its metres on unfamiliar streets; the learner's route against its shadow's and
against the shortest path, legs-weighted over the second half of the run.

## Targets

Barcelona has no observation of how a learner's knowledge or routes change, so every target comes
from elsewhere and says so. The sources considered (27-29 Nov 2026); what was fixed from them is in
the next section:

- **Route length against the shortest path**, for walkers who know the city. Bongiorno et al. 2021
  (*Nature Computational Science*, arXiv 2103.07104): 355,000 walking trips by 12,251 smartphone users
  over a year in Boston and San Francisco, map-matched, trips of 200 m or more and at most 80% longer
  than the shortest path; the relative excess grows with distance up to about 1 km and then levels
  off. The Supplementary Information (Table 1) gives the level: total metres +12.9% over the
  shortest paths in Boston and +11.1% in San Francisco (medians +11.1% and +9.0%), and 33% of the
  paths of 616 users with repeated trips are the shortest path. The distance curve is only in
  Figure 1-B, the users' residence and familiarity are unknown, and the tracks are not shared (a
  100-trip sample is on Zenodo). The model's outcome is `vs_shortest`, to be computed on legs of
  200 m or more and at most 80% over the shortest, as theirs; the one-day smoke run gave 13-25%
  unfiltered.
- **A resident's walked excess over the shortest path**: 13.1% and 8.1% for people who had lived
  in Freiburg over a year, walking short central routes after being asked for the shortest
  (Hölscher, Tenbrink and Wiener 2011, *Cognition* 121, 228-247; no newcomer group). A level for
  the 800 m residents' `vs_shortest`, with the caveat that the task asked for the shortest route.
- **The shape of a newcomer's growth**: the local area is learnt in days and the city over months
  (Spencer and Weetman 1981, *Trans. Inst. Br. Geogr.* 6, 375-384: 30 newcomers to Sheffield,
  sketch maps on day 2, week 3 and week 11; counts of elements not given), and a number of
  distinct places that grows sub-linearly in time (Song et al. 2010). Beguin and Leiva Romero 1996
  (*Env. Plann. A* 28, 687-708) give the one quantitative curve: newcomers to Louvain-la-Neuve at
  2, 5 and 8 months, against third-year residents. Knowledge of the home neighbourhood and the
  centre is near the residents' level within months; neighbourhoods outside the activity space
  grow steadily and reach 60-75% of it at 8 months. The outcome would be the newcomers' known
  network by distance from the anchors over the 120 days, a shape rather than a level.
- **Walking tracks in Barcelona**: Larroya et al. 2023 (*Sci. Data* 10:428; data doi 10.34810/data523)
  share 83 GPS tracks of students aged 14-16 walking between home and school on one day, about 48 of
  them inside the model's area, the first or last 20-50 s cut. Measured on 30 Nov
  (`analysis/validation/Barcelona/larroya_routes.py`), before any hypercube point was scored: 15 tracks match
  the network well (the rest are outside it or cross paths it lacks), median shortest path 444 m,
  total excess **1.4%**, 60% within 0.5% of the shortest length. Not a target: 15 teenagers on one
  short grid trip each, and a match inside a 25 m corridor that biases the excess down. It agrees
  with Muffato et al. 2021 (56% of students walking the shortest path on a campus they had known
  for a year, when asked for it) that a route walked daily is mostly the shortest, which is what
  the `equal_length` check below asks of the model.

## Targets and rules, fixed 29 Nov 2026

Fixed after reading the three base runs of the Calibration design (seeds 20261401-03) with
`analysis/validation/Barcelona/learning_routes.py`, to check that the measures can be computed, and before any
of the hypercube's points was scored. Base values are given below. Measures are leg by leg from
`trip_diagnostic.csv`: a leg's walked length is the sum of its edges' `length`, its shortest path is
Dijkstra on the whole network between its first and last node, and the excess is walked over
shortest minus 1. Learners only (shadows never walk), legs from day 61 to 120.

**Calibration target.** `excess_total` of the 800 m residents: total walked metres over total
shortest metres minus 1, on legs whose shortest path is 200 m or more and whose excess is at most
80%, Bongiorno et al.'s filter. Observed **0.12**: Bongiorno et al. 2021 give 0.129 (Boston) and
0.111 (San Francisco) on the same filter, Hölscher et al. 2011 0.08-0.13 for residents of Freiburg.
Observation SD 0.01 (half the spread of those values) and model discrepancy SD 0.02 (other cities,
GPS map-matching against a model's network, and Hölscher's walkers were asked for the shortest
route). A point is plausible when |emulated - 0.12| / sqrt(0.01² + 0.02² + emulator variance +
seed variance) < 3, as in the cityImage and night protocols; the seed variance is from the two
seeds at each point. Base: 0.140, 0.156, 0.149.

**Checks, reported and not calibrated.**
- `equal_length`, the share of filtered legs within 0.5% of the shortest length (grid ties
  count), against Bongiorno et al.'s 33% of paths identical to the shortest path, a lower bound for
  the same measure on lengths (Muffato et al. 2021: 56% when asked for the shortest; Larroya et
  al.'s Barcelona tracks: 60%, above). Base: 0.14-0.15 for residents. The share depends mostly on
  `perceptionErrorSD` (fixed at 0.10, a multiplier on every street), which the hypercube does not
  vary; a calibrated point is expected to fail this check, and the failure is itself the result:
  the model spreads its excess over almost every leg, where walkers take the shortest path a third
  of the time.
- `excess_total` of the newcomers, with no target (Bongiorno's walkers are of unknown familiarity).
  Base: 0.135-0.153.

**Validation rule.** At each calibrated point (the plausible point closest to 0.12; if the
plausible region is empty, the base point, and the stage is reported as a failed calibration),
five seeds (20261601-05), 240 days, `--snapshotDays=60,150,240` (Beguin and Leiva Romero's 2, 5 and
8 months). For each newcomer, known street length (`snapshots/edges.csv`) in two rings by distance
from its nearest anchor (`anchors.csv`): **core** within 500 m, **periphery** 1-2 km. Beguin and
Leiva Romero's landmarks and neighbourhoods identified grow, from 2 to 8 months, by 6-23% in the
home neighbourhood and the centre and by 43-103% in neighbourhoods about 1 km away outside the
students' activity space; the periphery is still growing at 8 months. Passed when, on the mean
over newcomers and seeds:
1. periphery growth from day 60 to 240, relative to day 60, is at least twice the core's;
2. core growth from day 150 to 240 is less than from day 60 to 150 (the core saturates);
3. periphery growth from day 150 to 240 is at least half that from day 60 to 150 (it still grows).

Street length is a proxy for landmarks and neighbourhoods named: the rule tests the shape, not a
level. Memory decay has no target: Ishikawa (2013) and Corazzini et al. (2008) measure errors after
one learning session, not a known area, and agree only that a route not rehearsed is partly lost
over months while survey knowledge holds. Kapaj, Hilton and Fabrikant (2024) retested 25 people two
years after one walk of a 1 km route: turning directions were recalled as well as at first,
landmarks less well but above chance. A route walked once is then partly known for years, where the
model forgets a street walked once in about a month; reported with the validation, not calibrated.

## Calibration design, fixed 27 Nov 2026

Factors and ranges as in the Sensitivity stage: `uncertaintyPremium` 0-0.5, `unfamiliarErrorMultiple`
1-4, `memoryThreshold` 0.25-1 (the three that act most), `halfLife` 7-28 and `meaningfulnessGain` 0-1
(weak effects on memory outcomes); `consolidatedShare` 0.32, `consolidatedHalfLife` 365,
`awarenessThreshold` 0.1 and `discoveryProbability` 0.05 at the year runs' values (inert, or no
ratio above 2). 40 points (seed 20261127 for the hypercube) x seeds 20261501 and 20261502, and the
base on seeds 20261401-20261403, so the code can be compared with the Sensitivity stage's base runs
on the same seeds. Code: `gdsl1:~/checkouts/learn_tree`, a worktree at `2b0657b` (commits of 27 Nov,
unpushed; slow tests 18 of 18 green there); launched 27 Nov 23:00 UTC, 10 at a time, log
`~/runs/Learning/2026-11-27_barcelona-sensitivity-lhs/logs/logs/SUMMARY`. Finished 30 Nov 10:11 UTC, 83 of 83 runs at rc=0.

## Changes before scoring, 30 Nov 2026

Made after the first Calibration design had run (83 of 83, 30 Nov 10:11 UTC) and **before any of
its runs was scored**; only its three base runs had been read, to check the measures (29 Nov).

**Why.** The data give two quantities - a route's excess over the shortest path and the shape of a
newcomer's growth - against nine unsourced parameters, five of them varied. The Sensitivity stage
had shown that several overlap: `uncertaintyPremium` and `unfamiliarErrorMultiple` move route length
in opposite directions, so only their balance can be identified; `halfLife`, `memoryThreshold`,
`consolidatedShare` and `consolidatedHalfLife` together set one quantity, how long a street walked
once stays known; `meaningfulnessGain` has no source and acts only on residents' growth. And
`consolidatedShare` = 0.32 had been read off Menzemer et al. 2026 as 0.28 / 0.88, a ratio of two
forced-choice accuracies with chance at 25-50%, which is not a share of knowledge kept (paper read in
full on 30 Nov). It has no source now.

**What changed.**
- Fixed: `unfamiliarErrorMultiple` = 1 (an unknown street costs more but carries no extra error);
  `meaningfulnessGain` = 0 (the mechanism is off); `halfLife` = 14 days (Ishikawa 2013: route and
  landmark knowledge fall most in the first two weeks); `memoryThreshold` = 0.5 (with `halfLife`
  fixed, a unit); `consolidatedHalfLife` = 365, `awarenessThreshold` = 0.1 and
  `discoveryProbability` = 0.05 (inert at 120 days).
- Varied: `uncertaintyPremium` 0-0.5 and `consolidatedShare` 0.2-0.8. The second straddles the
  threshold: below 0.5 a street an integrator walks once is lost in about a month unless walked
  again; above, it stays known for months, as Kapaj et al. 2024 (route directions kept two years
  after one walk), Menzemer et al. 2026 (about 70% of the above-chance accuracy kept at 12 weeks)
  and Corazzini et al. 2008 (no loss within a month) suggest. Non-integrators and imprecise
  navigators keep 0.4 of it (`unintegratedKeep`), below the threshold either way.
- The new Calibration design: 20 points (hypercube seed 20261130) x seeds 20261701-02, and its base
  (`uncertaintyPremium` 0.25, `consolidatedShare` 0.32) on seeds 20261401-03; same code
  (`~/checkouts/learn_tree` at `2b0657b`: the changes are parameter values), log `~/runs/Learning/2026-11-30_barcelona-calibration/logs/SUMMARY`.
  The first design is kept as the second part of the Sensitivity stage.
- The target and its rule are unchanged: `excess_total` of the 800 m residents against 0.12. It
  should constrain `uncertaintyPremium`; `consolidatedShare` acted weakly on route length in the
  screen, so its plausible range may stay wide.
- Validation runs at two points instead of one, `consolidatedShare` 0.3 and 0.7, each at the
  plausible `uncertaintyPremium` closest to the target, so Beguin and Leiva Romero's shape tests
  the one qualitative choice the sources leave open. Each point is judged on the three rules above;
  if both pass or both fail, that is the result. If the target excludes one of the two values, only
  the other is run, and that is recorded.
- Added to the Validation: at the first point, two runs each at `perceptionErrorSD` 0.05 and 0
  (seeds 20261601-02), reporting `equal_length`, to test whether the failed check comes from the
  perception error.
- Larroya et al. 2023 stays a source for the `equal_length` check, not a target.

**Stated assumptions, not calibrated.** Every learner's route-choice activation comes from
Muenster's survey; the visibility cone (100 degrees), the 20 m buffer, the landmark and easiness
thresholds and the vividness smoothing have no source and are not varied. The integrator -
imprecise gap is not an outcome: about 12 learners per profile cannot measure it.


## Changes after scoring began

None yet.
