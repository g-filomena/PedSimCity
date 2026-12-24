# Turin: the night model against observed presence

The model's streets after dark against Vodafone's presence counts, in Turin, on the 216 m cells (quadkeys)
and the nine time bands of the Vodafone API. The protocol, what each stage found and every change after
scoring began are in `src/main/java/pedsim/night/CALIBRATION_VALIDATION.md`.

| folder | what is in it |
|---|---|
| `*.py`, here | the validation series of November 2026, in the order below |
| `checks/` | readings made after Validation, exploratory: each is an entry of the protocol |
| `plots/` | figures and videos, and the eight runs they are drawn from |
| `stages/<stage>/` | what each stage ran, as it ran: designs, drivers, logs |
| `results/<stage>/` | what each stage found; the paper and the results site read their numbers here |
| `september/` | the first comparison, of September 2026, on an earlier network and model: superseded, kept for its account of what the observed side contains |

## The series

| script | what it does | stage |
|---|---|---|
| `night_sweep.py` | designs, runs and Morris effects | Variability, Sensitivity, Calibration, Validation |
| `night_score.py` | every measure, one row per run set; `baseline` is walking spread by street length | all |
| `night_calibrate.py` | history matching on the scored runs | Calibration |
| `night_validation_rule.py` | default against calibrated on every season, by the rule fixed before scoring | Validation |
| `night_twins.py` | the A/B twins at zero, default and calibrated weights | Validation |

## The checks

| script | question |
|---|---|
| `night_calibrate_night.py` | what Calibration finds on the night targets alone |
| `night_pedestrian_target.py` | whether the result holds against estimates of pedestrians only |
| `night_identifiability.py` | whether Vodafone can see the route-choice parameters at all |
| `night_cuebiq_baseline.py`, `night_cuebiq_partial.py` | how well Cuebiq's map is ranked without a model |
| `osm_routes.py` | the model's routes against public GPS traces |

## The figures

`plots/run_validation.sh` makes the runs on gdsl1; `night_prepare_data.py` reads them and writes
`data/night_cache.pkl` and the tables; then `night_videos.py`, `night_images.py` and `night_tables_pdf.py`
draw. `night_route_terms.py` stands alone. The output goes to `figures/night/`; `data/` and `figures/` are
not in git. `night_common.py` holds the colours, sizes and bands, and `vfgrid.py` and `vfstyle.py` are copies of
the files of the same name in PedSimCity-observed: change both.

## Observed data

They are in `PedSimCity-observed`, beside this repository, never here: `../observed.py` says where, and
`$PEDSIM_OBSERVED` moves it. `torino_vodafone/data/torino_presence.gpkg` is the file these scripts read.

Vodafone counts people present, by any mode, not people walking: it can judge where and when presence is
higher, not how many walk. `september/METHODS_VALIDATION.md` measures how much of it is not walking.

## Environment

`conda activate geovis`, then `python`. Calling `envs/geovis/python.exe` without activating leaves its
libraries off the PATH, and a render dies part-way with no traceback.
