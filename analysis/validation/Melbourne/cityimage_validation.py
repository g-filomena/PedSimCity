#!/usr/bin/env python3
"""Validation: does a model beat the shortest path, by the protocol's rule?

Reads the Validation scores (`results/validation/scores_<year>_<daytype>_<hours>.csv`, one row per
run and scenario) and, for every target, every model and every arm, the paired difference in
Kendall's tau-b against `ROAD_DISTANCE` on the same seed (same trips):

  default     the model at its defaults, from the `val_default_s<n>` runs, which also walk
              `ROAD_DISTANCE`; overall and per block, 20 seeds.
  calibrated  overall: the model at the point calibrated on every block (`val_<M>_all_s<n>`),
              20 seeds. Per block: the model at the point of the fold that held that block out
              (`val_<M>_f<k>_s<n>`, 5 seeds), scored on block k only, so no block is scored at a
              point it helped choose.

Each difference has a 95% percentile interval from a bootstrap over seeds. The rule
(`src/main/java/pedsim/cityimage/CALIBRATION_VALIDATION.md`, *Measures*): a model beats the shortest
path when the difference is positive and its interval excludes zero overall and in at least three of
the four held-out blocks. The held-out blocks are defined on the calibration target (2025 weekday
07-19); on the other targets the block scores are reported the same way, as robustness.

    python cityimage_validation.py
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
NULL = "ROAD_DISTANCE"
BLOCKS = range(4)
SEED = re.compile(r"_s(\d+)_")


def seed_of(run_id: str) -> int:
    return int(SEED.search(run_id + "_").group(1))


def boot(diff: np.ndarray, reps: int, rng: np.random.Generator) -> tuple[float, float]:
    idx = rng.integers(0, len(diff), size=(reps, len(diff)))
    means = diff[idx].mean(axis=1)
    return float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5))


def paired(model: pd.Series, null: pd.Series, reps: int, rng) -> dict:
    """model, null: tau-b indexed by seed. Paired on the common seeds."""
    common = model.index.intersection(null.index)
    d = (model.loc[common] - null.loc[common]).to_numpy(float)
    lo, hi = boot(d, reps, rng)
    return {"seeds": len(d), "tau_model": float(model.loc[common].mean()),
            "tau_null": float(null.loc[common].mean()), "diff": float(d.mean()),
            "sd": float(d.std(ddof=1)) if len(d) > 1 else np.nan, "lo": lo, "hi": hi,
            "beats": lo > 0, "loses": hi < 0}


def score_target(df: pd.DataFrame, target: str, reps: int, rng) -> list[dict]:
    df = df.assign(seed=df["run_id"].map(seed_of))
    default = df[df.run_id.str.startswith("val_default_")]
    null = default[default.scenario == NULL].set_index("seed")
    models = sorted(set(default.scenario) - {NULL})
    rows = []
    for m in models:
        arms = {
            "default": (default[default.scenario == m].set_index("seed"), {}),
            "calibrated": (df[df.run_id.str.startswith(f"val_{m}_all_")].set_index("seed"),
                           {k: df[df.run_id.str.startswith(f"val_{m}_f{k}_")].set_index("seed")
                            for k in BLOCKS}),
        }
        for arm, (overall, folds) in arms.items():
            for measure in ("kendall", "spearman"):
                r = paired(overall[f"all_{measure}"], null[f"all_{measure}"], reps, rng)
                rows.append({"target": target, "model": m, "arm": arm, "measure": measure,
                             "scope": "all", **r})
                for k in BLOCKS:
                    src = folds.get(k, overall)
                    r = paired(src[f"block_{k}_{measure}"], null[f"block_{k}_{measure}"], reps, rng)
                    rows.append({"target": target, "model": m, "arm": arm, "measure": measure,
                                 "scope": f"block_{k}", **r})
    return rows


def verdicts(res: pd.DataFrame) -> pd.DataFrame:
    out = []
    kend = res[res.measure == "kendall"]
    for (target, model, arm), g in kend.groupby(["target", "model", "arm"], sort=False):
        overall = g[g.scope == "all"].iloc[0]
        blocks = g[g.scope != "all"]
        n_beat = int(blocks.beats.sum())
        out.append({"target": target, "model": model, "arm": arm,
                    "tau_model": overall.tau_model, "tau_null": overall.tau_null,
                    "diff": overall["diff"], "lo": overall.lo, "hi": overall.hi,
                    "blocks_beaten": n_beat, "blocks_lost": int(blocks.loses.sum()),
                    "rule_met": bool(overall.beats and n_beat >= 3)})
    return pd.DataFrame(out)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scores", type=Path, default=HERE / "results" / "validation")
    p.add_argument("--reps", type=int, default=10000)
    p.add_argument("--seed", type=int, default=20261204)
    args = p.parse_args()
    rng = np.random.default_rng(args.seed)

    rows = []
    for f in sorted(args.scores.glob("scores_20*.csv")):
        target = f.stem.removeprefix("scores_")
        rows += score_target(pd.read_csv(f), target, args.reps, rng)
    res = pd.DataFrame(rows)
    ver = verdicts(res)
    res.to_csv(args.scores / "validation_paired.csv", index=False)
    ver.to_csv(args.scores / "validation_verdicts.csv", index=False)

    pd.set_option("display.width", 200)
    print("=== tau-b difference against ROAD_DISTANCE, overall, 95% bootstrap over seeds ===")
    print(ver.round(3).to_string(index=False))
    main_t = res[(res.target == "2025_weekday_7-19") & (res.measure == "kendall")]
    print("\n=== by block, calibration target (2025 weekday 07-19) ===")
    print(main_t[["model", "arm", "scope", "seeds", "tau_model", "tau_null", "diff", "lo", "hi"]]
          .round(3).to_string(index=False))
    print(f"\nwrote {args.scores / 'validation_paired.csv'} and validation_verdicts.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
