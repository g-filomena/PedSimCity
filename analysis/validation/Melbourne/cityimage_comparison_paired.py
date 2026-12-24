#!/usr/bin/env python3
"""Comparison, read element by element: each scenario against its own heuristic and the shortest path.

The protocol's reference is ROAD_DISTANCE alone. This reading, added after Validation (14 Dec 2026,
protocol entry and paper appendix "Deviations"), separates what an element adds from what its
heuristic does: an angular scenario is also compared with ANGULAR_CHANGE, a distance scenario with
ROAD_DISTANCE. Scores are those Comparison already wrote (`scores.csv`, one row per run and
scenario); nothing is re-simulated.

Pairs share a run id (same seed, same OD weighting, same trips). For each OD weighting, scenario,
reference and target (overall and each block), the mean paired difference in Kendall's tau-b and a
95% bootstrap interval over seeds.

    python cityimage_comparison_paired.py --scores results/vista_comparison/scores.csv \\
        --out results/vista_comparison/paired.csv
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

TARGETS = ["all", "block_0", "block_1", "block_2", "block_3"]


def own_heuristic(scenario: str) -> str:
    if scenario == "ANGULAR_CHANGE" or scenario.endswith("_ANGULAR"):
        return "ANGULAR_CHANGE"
    return "ROAD_DISTANCE"


def bootstrap(diff: np.ndarray, rng: np.random.Generator, n: int) -> tuple[float, float]:
    idx = rng.integers(0, len(diff), size=(n, len(diff)))
    means = diff[idx].mean(axis=1)
    return float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scores", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--resamples", type=int, default=10_000)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    scores = pd.read_csv(args.scores)
    # run ids look like elem_<od>_s<seed>_<lengths>: od is 'w' (floor area) or 'u' (uniform)
    scores["od"] = scores["run_id"].str.split("_").str[1].map({"w": "floor_area", "u": "uniform"})
    rng = np.random.default_rng(args.seed)

    rows = []
    for od, g in scores.groupby("od"):
        for target in TARGETS:
            wide = g.pivot_table(index="run_id", columns="scenario", values=f"{target}_kendall")
            for scenario in wide.columns:
                for reference in dict.fromkeys(["ROAD_DISTANCE", own_heuristic(scenario)]):
                    if scenario == reference:
                        continue
                    diff = (wide[scenario] - wide[reference]).dropna().to_numpy()
                    lo, hi = bootstrap(diff, rng, args.resamples)
                    rows.append(
                        {
                            "od": od,
                            "target": target,
                            "scenario": scenario,
                            "reference": reference,
                            "reference_kind": "own_heuristic"
                            if reference == own_heuristic(scenario)
                            else "shortest_path",
                            "tau_b": wide[scenario].mean(),
                            "diff": diff.mean(),
                            "lo": lo,
                            "hi": hi,
                            "excludes_zero": lo > 0 or hi < 0,
                            "seeds": len(diff),
                        }
                    )
    out = pd.DataFrame(rows)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    out.to_csv(args.out, index=False, float_format="%.4f")
    print(f"{len(out)} rows -> {args.out}")


if __name__ == "__main__":
    main()
