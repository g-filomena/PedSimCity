# Validation against observed data

One folder per city, the same layout in each. The protocol of each series - questions, data, stages,
the rules fixed before scoring, and every change after - is in its module:
`src/main/java/pedsim/<module>/CALIBRATION_VALIDATION.md`.

| city | module | observed | protocol |
|---|---|---|---|
| `Torino/` | night | Vodafone presence | `night/CALIBRATION_VALIDATION.md` |
| `Melbourne/` | cityImage | Pedestrian Counting System | `cityimage/CALIBRATION_VALIDATION.md` |
| `Barcelona/` | learning | Larroya et al. 2023 home-to-school tracks (a reported source, not a target) | `learning/CALIBRATION_VALIDATION.md` |

## Where each thing lives

| what | where | in git |
|---|---|---|
| observed data: download, preparation, licence | `Scripts/PedSimCity-observed/<city>_<source>/`, beside this repository; copies on `gdsl1` | its code only, in its own private repository |
| scoring, calibration, figures | `<City>/*.py`; in Torino also `checks/` and `plots/` | yes |
| what each stage ran: designs, sets, drivers, logs | `<City>/stages/<stage>/` | yes |
| what each stage found: scores, effects, calibrated point, rule, tables | `<City>/results/<stage>/` | yes |
| runs | `gdsl1:~/runs/<Model>/<date>_<experiment>/`: `data/` (one file per run), `logs/`, `results/`, `RUN.md` | no |

**Results are read, not recomputed, by whatever reports them.** The paper and the results site take
their numbers from `results/`, so they cannot disagree with each other or with the protocol. Observed
data never enter this repository; only aggregate scores against them do. The scripts take the path of the
observed data from `observed.py`.

`stages/` holds the stage's files as they ran, renamed by stage; a driver or a log may still name the
file it had on `gdsl1`, with the stage's old code: Torino `B1` Variability, `B2` Sensitivity, `B3` Calibration, `B4`
Validation; Melbourne `A1` Variability, `A2` Comparison (`A2L` with VISTA lengths, `A2b` of barriers), `A3` Sensitivity,
`A4` Calibration, `A5` Validation. Everywhere else stages and measures have names, not codes. A stage that has not been scored has a folder in `stages/` and none in
`results/`.

## Stages

**Torino** (`gdsl1:~/runs/Night/`: `2026-11-15_paper-variability`, `2026-11-15_paper-sensitivity`,
`2026-11-24_paper-calibration`, `2026-11-25_paper-validation`, `2026-11-27_paper-twins`, inputs in
`2026-11-15_paper-series-common`); here: `variability/`, `sensitivity/`, `calibration/`, `validation/`;
the twin experiments in `twins/` (`validation` = Validation's twins, `sixteen_arms` = the paper's sixteen
arms, `superseded/` = Validation's first twins, which drew their days apart); `smoke/`.
`results/validation/baseline_street.csv` is the yardstick the site compares against, walking spread by
street length (`night_score.py baseline`).

**Melbourne** (`gdsl1:~/runs/PedSimCityImage/<date>_melbourne-<stage>/`): `variability/`, `comparison/`, `vista_comparison/`,
`barrier_comparison/`, `sensitivity/`, `local_landmark_sensitivity/`, `calibration/`, `validation/`
(one score file per year and day type); `smoke/`.

**Barcelona** (`gdsl1:~/runs/Learning/`: `2026-11-13_barcelona-sensitivity`,
`2026-11-27_barcelona-sensitivity-lhs`, `2026-11-30_barcelona-calibration`): `sensitivity/` (Morris),
`sensitivity_lhs/` (its Latin hypercube), `calibration/` (running). The
observed tracks measured on the model's network, by `larroya_routes.py`, are with the observed data:
`PedSimCity-observed/barcelona_larroya/data/matched/tracks.csv`.

## Adding a stage's results

When a stage is scored on `gdsl1`, copy its design, sets, driver and logs into `stages/<stage>/` and its
outputs into `results/<stage>/`, under plain names; then say so in the protocol's *Changes after scoring
began*.
