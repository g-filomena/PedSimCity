#!/usr/bin/env python3
"""Exploratory: a population that mixes route-choice models, scored on Melbourne's counters.

Street volumes add over trips, so a population in which a share w_s of trips follows scenario s
walks, in expectation, sum_s w_s V_s on the same origins and destinations. Every scenario of a
Comparison run (`elem_w_s<n>_L`: floor-area OD, VISTA lengths, defaults) walks the same trips, so its
`streetVolumes` columns can be mixed without running anything.

Two mixtures, each scored as the protocol scores a model (Kendall's tau-b against the counters'
shares, paired with ROAD_DISTANCE on the same seed, 95% bootstrap over seeds):

  survey      the shares of Muenster's route-choice survey (`Muenster/Muenster_clusters.csv`, row
              POPULATION), turned into scenarios as the empirical module draws an agent's model
              (`EmpiricalAgentProperties.randomizeRouteChoiceParameters`), by Monte Carlo over its
              standard deviations. Nothing is fitted to Melbourne: a transfer test. Combinations
              with no cityImage scenario (regions with local or distant landmarks, barriers with
              distant landmarks) are left out and the rest renormalised; their share is reported.
  calibrated  the shares fitted to Melbourne, by block: for held-out block k, the weights that
              maximise the mean tau-b on the other three blocks over seeds 1-5, scored on block k
              over seeds 6-10. Overall, fitted on every block over seeds 1-5, scored over 6-10.
              Compared with the single scenario chosen the same way, so that what is measured is
              what mixing adds over choosing one model.

The Comparison runs informed the choice of the models calibrated in the protocol, and five seeds
per side make a thin bootstrap, so none of this is a Validation result.

    python cityimage_mixture.py --volumes <dir of elem_w_s*_L runs, or of elem_w_s*_L.csv files> \\
        --targets <melbourne_counts/data/sensor_targets_2025.csv> \\
        --link <melbourne_counts/data/sensor_edge_link.csv> --out results/mixture
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd

from cityimage_sweep import usable_counters
from cityimage_validation import paired

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
from observed import MELBOURNE_COUNTS  # noqa: E402

NULL = "ROAD_DISTANCE"
BLOCKS = range(4)
FIT_SEEDS, TEST_SEEDS = range(1, 6), range(6, 11)
H = {"distance": "DISTANCE", "angular": "ANGULAR"}


# ------------------------------------------------------------------------ survey weights ----


def survey_row(path: Path, row: str) -> dict[str, float]:
    table = pd.read_csv(path, index_col=0)
    return table.loc[row].to_dict()


def scenario_for(regions: bool, subgoal: str, distant: bool, heuristic: str) -> str | None:
    """The cityImage scenario an empirical agent's model is, or None if there is none.

    subgoal: "local", "barrier" or "none". An agent using elements that activated none of them
    is given local landmarks, as in `activateElements`."""
    if not (regions or distant or subgoal != "none"):
        subgoal = "local"
    h = H[heuristic]
    key = (regions, subgoal, distant)
    table = {
        (False, "local", False): f"LOCAL_LANDMARKS_{h}",
        (False, "local", True): f"LANDMARKS_{h}",
        (False, "none", True): f"DISTANT_LANDMARKS_{h}",
        (False, "barrier", False): f"BARRIER_{h}",
        (True, "none", False): f"REGION_{h}",
        (True, "barrier", False): f"REGION_BARRIER_{h}",
    }
    return table.get(key)


def survey_weights(row: dict, draws: int, rng: np.random.Generator) -> tuple[pd.Series, float]:
    """Scenario shares of `draws` agents drawn as the empirical module draws them, and the share
    of agents whose model has no cityImage scenario."""
    def sample(name):
        mean, sd = row[f"{name}_mean"], row[f"{name}_std"]
        return np.clip(mean + rng.standard_normal(draws) * sd, 0.0, 1.0) if sd > 0 else \
            np.full(draws, np.clip(mean, 0.0, 1.0))

    def choose(*weights):
        """weightedChoice: index of the option drawn in proportion to the non-negative weights."""
        w = np.column_stack(weights)
        total = w.sum(axis=1)
        u = rng.random(draws) * total
        return (u[:, None] > np.cumsum(w, axis=1)).sum(axis=1)

    elements = choose(sample("usingElements"), sample("noElements")) == 0
    minimisation = choose(sample("onlyDistance"), sample("onlyAngular"))
    local = choose(sample("distanceHeuristic"), sample("angularHeuristic"))
    regions = rng.random(draws) < sample("regions")
    p_ll, p_bar = sample("routeMarks"), sample("barriers")
    subgoal = choose(p_ll, p_bar, np.maximum(0.0, 1.0 - p_ll - p_bar))
    distant = rng.random(draws) < sample("distantLandmarks")

    names = []
    for i in range(draws):
        if not elements[i]:
            names.append(NULL if minimisation[i] == 0 else "ANGULAR_CHANGE")
        else:
            names.append(scenario_for(bool(regions[i]), ("local", "barrier", "none")[subgoal[i]],
                                      bool(distant[i]),
                                      "distance" if local[i] == 0 else "angular"))
    s = pd.Series(names)
    unmapped = float(s.isna().mean())
    shares = s.dropna().value_counts(normalize=True)
    return shares, unmapped


# ------------------------------------------------------------------------------ volumes ----


def load_runs(folder: Path, counters: pd.DataFrame) -> dict[int, pd.DataFrame]:
    """Per seed, the counters x scenarios matrix of volumes on each counter's edge."""
    runs = {}
    for run in sorted(folder.glob("elem_w_s*_L*")):
        seed = int(re.search(r"_s(\d+)_", run.name).group(1))
        files = [run] if run.is_file() else sorted((run / "streetVolumes").glob("*.csv"))
        volumes = pd.read_csv(files[-1]).drop(columns=["total"], errors="ignore")
        merged = counters.merge(volumes, on="edgeID", how="left").fillna(0.0)
        runs[seed] = merged
    return runs


def tau_many(model: np.ndarray, observed: np.ndarray) -> np.ndarray:
    """Kendall's tau-b of each row of `model` (candidates x counters) against `observed`."""
    iu = np.triu_indices(model.shape[1], k=1)
    dy = np.sign(np.subtract.outer(observed, observed))[iu]
    dx = np.sign(model[:, iu[0]] - model[:, iu[1]])
    denominator = np.sqrt(np.abs(dx).sum(axis=1) * np.abs(dy).sum())
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(denominator > 0, (dx * dy).sum(axis=1) / denominator, np.nan)


def mean_tau(runs: dict, seeds, scenarios: list[str], weights: np.ndarray, mask=None) -> np.ndarray:
    """Mean tau-b over `seeds` of each weight vector (rows of `weights`) on the counters in mask."""
    out = []
    for seed in seeds:
        table = runs[seed] if mask is None else runs[seed][mask(runs[seed])]
        mixed = weights @ table[scenarios].to_numpy(float).T
        out.append(tau_many(mixed, table.share.to_numpy(float)))
    return np.nanmean(np.vstack(out), axis=0)


def per_seed(runs: dict, seeds, scenarios: list[str], w: np.ndarray, block=None) -> pd.Series:
    taus = {}
    for seed in seeds:
        table = runs[seed] if block is None else runs[seed][runs[seed].block == block]
        mixed = table[scenarios].to_numpy(float) @ w
        taus[seed] = float(tau_many(mixed[None, :], table.share.to_numpy(float))[0])
    return pd.Series(taus)


def fit(runs, seeds, scenarios, mask, candidates: int, rng) -> tuple[np.ndarray, float]:
    """Weights on the simplex maximising mean tau-b: Dirichlet search, then a local one."""
    k = len(scenarios)
    pool = np.vstack([np.eye(k), np.full((1, k), 1 / k), rng.dirichlet(np.ones(k), candidates),
                      rng.dirichlet(np.full(k, 0.3), candidates)])
    score = mean_tau(runs, seeds, scenarios, pool, mask)
    best, best_score = pool[np.nanargmax(score)], np.nanmax(score)
    for scale in (200.0, 1000.0, 5000.0):
        local = rng.dirichlet(best * scale + 1e-3, candidates)
        s = mean_tau(runs, seeds, scenarios, local, mask)
        if np.nanmax(s) > best_score:
            best, best_score = local[np.nanargmax(s)], np.nanmax(s)
    return best, float(best_score)


# --------------------------------------------------------------------------------- main ----


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--volumes", type=Path, required=True)
    p.add_argument("--targets", type=Path, required=True)
    p.add_argument("--link", type=Path, required=True)
    p.add_argument("--blocks", type=Path, default=MELBOURNE_COUNTS / "sensor_blocks.csv")
    p.add_argument("--survey", type=Path,
                   default=REPO / "src/main/resources/Muenster/Muenster_clusters.csv")
    p.add_argument("--row", default="POPULATION")
    p.add_argument("--draws", type=int, default=200_000)
    p.add_argument("--candidates", type=int, default=4000)
    p.add_argument("--reps", type=int, default=10000)
    p.add_argument("--seed", type=int, default=20261204)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    rng = np.random.default_rng(args.seed)
    args.out.mkdir(parents=True, exist_ok=True)
    pd.set_option("display.width", 200)

    counters = usable_counters(pd.read_csv(args.targets), pd.read_csv(args.link),
                               pd.read_csv(args.blocks))
    runs = load_runs(args.volumes, counters)
    scenarios = [c for c in runs[min(runs)].columns
                 if c not in counters.columns and c != "edgeID" and c != "DISTANT_LANDMARKS"]
    print(f"{len(counters)} counters, seeds {sorted(runs)}, {len(scenarios)} scenarios")

    shares, unmapped = survey_weights(survey_row(args.survey, args.row), args.draws, rng)
    w_survey = shares.reindex(scenarios, fill_value=0.0).to_numpy(float)
    print(f"\n=== survey mixture ({args.row}); {unmapped:.1%} of agents have no scenario ===")
    print(shares.round(3).to_string())

    rows, weights = [], {"survey": dict(zip(scenarios, w_survey.round(4)))}
    every = sorted(runs)
    null = {b: per_seed(runs, every, [NULL], np.ones(1), b) for b in [None, *BLOCKS]}
    single = {s: {b: per_seed(runs, every, [s], np.ones(1), b) for b in [None, *BLOCKS]}
              for s in scenarios}

    def record(model, scope, taus, null_taus):
        r = paired(taus, null_taus, args.reps, rng)
        rows.append({"model": model, "scope": scope, **r})

    # survey: every seed, nothing fitted
    for b in [None, *BLOCKS]:
        record("survey", "all" if b is None else f"block_{b}",
               per_seed(runs, every, scenarios, w_survey, b), null[b])
    for s in ("LOCAL_LANDMARKS_DISTANCE", "LOCAL_LANDMARKS_ANGULAR", "ANGULAR_CHANGE"):
        for b in [None, *BLOCKS]:
            record(f"{s} (default)", "all" if b is None else f"block_{b}", single[s][b], null[b])

    # calibrated: fitted on seeds 1-5 off the held-out block, scored on 6-10 on it
    test = list(TEST_SEEDS)
    for b in [None, *BLOCKS]:
        mask = None if b is None else (lambda t, b=b: t.block != b)
        w, train = fit(runs, FIT_SEEDS, scenarios, mask, args.candidates, rng)
        train_single = {s: mean_tau(runs, FIT_SEEDS, [s], np.ones((1, 1)), mask)[0]
                        for s in scenarios}
        chosen = max(train_single, key=train_single.get)
        scope = "all" if b is None else f"block_{b}"
        weights[f"calibrated_{scope}"] = {s: round(float(x), 4) for s, x in zip(scenarios, w)
                                          if x >= 0.005}
        weights[f"calibrated_{scope}"]["_train_tau"] = round(train, 4)
        weights[f"single_{scope}"] = chosen
        record("calibrated mixture", scope, per_seed(runs, test, scenarios, w, b),
               null[b].loc[test])
        record("calibrated single", scope, single[chosen][b].loc[test], null[b].loc[test])

    res = pd.DataFrame(rows)
    res.to_csv(args.out / "mixture_paired.csv", index=False)
    (args.out / "mixture_weights.json").write_text(json.dumps(weights, indent=1))
    verdict = (res.assign(block=res.scope != "all")
               .groupby("model", sort=False)
               .apply(lambda g: pd.Series({
                   "diff_all": g[~g.block].iloc[0]["diff"],
                   "lo": g[~g.block].iloc[0].lo, "hi": g[~g.block].iloc[0].hi,
                   "blocks_beaten": int(g[g.block].beats.sum()),
                   "blocks_lost": int(g[g.block].loses.sum()),
                   "rule_met": bool(g[~g.block].iloc[0].beats and g[g.block].beats.sum() >= 3)}),
                   include_groups=False))
    verdict.to_csv(args.out / "mixture_verdicts.csv")
    print("\n=== tau-b difference against ROAD_DISTANCE ===")
    print(res[["model", "scope", "seeds", "tau_model", "tau_null", "diff", "lo", "hi"]]
          .round(3).to_string(index=False))
    print("\n=== by the protocol's rule ===")
    print(verdict.round(3).to_string())
    print("\n=== weights ===")
    print(json.dumps({k: v for k, v in weights.items() if k != "survey"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
