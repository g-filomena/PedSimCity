"""History matching on the night targets alone, from the Calibration runs: an exploratory re-reading after Validation.

The Calibration's 80 points vary `distanceWeight`, `walkShareHalfDistance`, `emptyStreetWeight` and
`emptyStreetRatio`. Its emulators are fitted here as night_calibrate.py fits them (same kernel, seed
variance, discrepancy and cut-off), but only the night targets are matched: the women's change after
dark (M3) and the centre-ring ratio after dark (M4, log); the day ratio is left out, and the fit
measure is M1 rho at night alone. Two samples of the space:

- ``night_only``     all four factors free;
- ``activity_fixed`` `distanceWeight` and `walkShareHalfDistance` at their defaults, the two
                     empty-street factors free.

    python night_calibrate_night.py results/calibration/scores.csv --seed-sd results/calibration/scores_seed.csv \\
        --out <new directory>

Writes, per sample, the factor ranges not ruled out, the best point and the emulated targets there
against the observed (``<sample>_ranges.csv``, ``points.csv``), and the emulators' leave-one-out
checks (``emulator_checks.csv``).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from night_calibrate import CUTOFF, SAMPLE, discrepancy_sd, emulate, emulator, loo_check, transform  # noqa: E402
from night_sweep import FACTORS  # noqa: E402

NAMES = ["distanceWeight", "walkShareHalfDistance", "emptyStreetWeight", "emptyStreetRatio"]
MATCHED = {"women_change": ("women_change_sim", "women_change_obs", "identity"),
           "centre_night": ("centre_ratio_night_sim", "centre_ratio_night_obs", "log")}
REPORTED = {**MATCHED, "centre_day": ("centre_ratio_day_sim", "centre_ratio_day_obs", "log")}
FIT = "rho_total_night"


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scores", type=Path)
    parser.add_argument("--seed-sd", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True)

    bounds = {n: (lo, hi) for n, lo, hi, _ in FACTORS}
    defaults = {n: d for n, _, _, d in FACTORS}
    to_unit = lambda n, v: (v - bounds[n][0]) / (bounds[n][1] - bounds[n][0])
    scores = pd.read_csv(args.scores)
    factors = pd.DataFrame([json.loads(f) for f in scores.factors])
    scores = pd.concat([scores.reset_index(drop=True), factors[NAMES]], axis=1)
    noise = pd.read_csv(args.seed_sd)
    seed_var = {k: float(transform(noise[sim], kind).groupby(noise.season).var(ddof=1).mean())
                for k, (sim, _, kind) in REPORTED.items()}

    rng = np.random.default_rng(20261202)
    samples = {"night_only": rng.random((SAMPLE, len(NAMES)))}
    fixed = rng.random((SAMPLE, len(NAMES)))
    for n in ("distanceWeight", "walkShareHalfDistance"):
        fixed[:, NAMES.index(n)] = to_unit(n, defaults[n])
    samples["activity_fixed"] = fixed
    named = {"default": [to_unit(n, defaults[n]) for n in NAMES],
             "protocol_calibrated": [to_unit(n, v) for n, v in
                                     json.loads((args.scores.parent / "calibrated.json").read_text()).items()]}

    emulators, checks, observed = {}, [], {}
    for season, g in scores.groupby("season"):
        x = np.column_stack([to_unit(n, g[n].to_numpy()) for n in NAMES])
        for key, (sim, obs, kind) in REPORTED.items():
            y = transform(g[sim].to_numpy(), kind)
            emulators[(season, key)] = emulator(x, y)
            observed[(season, key)] = float(transform(g[obs].iloc[0], kind))
            checks.append({"season": season, "output": key, **loo_check(x, y)})
        emulators[(season, FIT)] = emulator(x, g[FIT].to_numpy())
    pd.DataFrame(checks).to_csv(args.out / "emulator_checks.csv", index=False)

    def assess(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, dict]:
        worst, fit, values = np.zeros(len(points)), np.zeros(len(points)), {}
        for (season, key), gp in emulators.items():
            if key == FIT:
                fit += gp.predict(points) / 2
                continue
            mean, variance, _ = emulate(gp, points)
            z, kind = observed[(season, key)], REPORTED[key][2]
            values[(season, key)] = mean
            if key in MATCHED:
                i = np.abs(mean - z) / np.sqrt(variance + seed_var[key] + discrepancy_sd(z, kind) ** 2)
                worst = np.maximum(worst, i)
        return worst, fit, values

    rows = []
    for name, unit in [*samples.items(), *[(k, np.array([v])) for k, v in named.items()]]:
        worst, fit, values = assess(unit)
        real = pd.DataFrame({n: bounds[n][0] + unit[:, i] * (bounds[n][1] - bounds[n][0])
                             for i, n in enumerate(NAMES)})
        kept = worst < CUTOFF
        if name in samples:
            k = real[kept]
            pd.DataFrame({"q05": k.quantile(0.05), "median": k.median(), "q95": k.quantile(0.95)}
                         ).to_csv(args.out / f"{name}_ranges.csv")
            best = int(np.flatnonzero(kept)[fit[kept].argmax()]) if kept.any() else int(worst.argmin())
            share = float(kept.mean())
        else:
            best, share = 0, np.nan
        row = {"point": name, "share_not_ruled_out": share, **real.iloc[best].to_dict(),
               "max_implausibility": float(worst[best]), "rho_night_emulated": float(fit[best])}
        for (season, key), mean in values.items():
            to_value = np.exp if REPORTED[key][2] == "log" else (lambda v: v)
            row[f"{season}_{key}"] = float(to_value(mean[best]))
            row[f"{season}_{key}_obs"] = float(to_value(observed[(season, key)]))
        rows.append(row)
    points = pd.DataFrame(rows)
    points.to_csv(args.out / "points.csv", index=False)
    with pd.option_context("display.width", 200, "display.max_columns", 40):
        print(points.round(4).T.to_string())


if __name__ == "__main__":
    main()
