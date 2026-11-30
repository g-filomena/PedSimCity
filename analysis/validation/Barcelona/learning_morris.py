"""Morris screen of the learning module's unsourced parameters, on Barcelona.

    python learning_morris.py design   [--trajectories 10] [--out design.csv]
    python learning_morris.py launcher design.csv --overlay DIR --runs DIR [--parallel 14] [--out run.sh]
    python learning_morris.py collect  design.csv LOGDIR [--out outcomes.csv]
    python learning_morris.py effects  design.csv outcomes.csv [--out morris.csv]

The design holds three kinds of run, all on the model of the year runs (familiarity planning, aware
destinations, shadow pairs, FLEX, newcomers and 800 m residents):

  morris_t<T>_p<P>  Morris trajectories over PARAMETERS, all at one seed, so the agents, homes and
                    first days are shared and a step's difference is the parameter's.
  base_s<seed>      the base point (BASE) on five seeds: the run-to-run noise an effect is read
                    against.
  null_s<seed>      the base point with learning off: learner and shadow differ only by chance.

The ranges are the space searched, not claims about the city; none of the parameters has a source.

Outcomes, read from the day log of each run (collect):

  growth_new, growth_res  streets known beyond the community's gained since the learner was first
                          seen, mean over newcomers / over 800 m residents, at the last sampled day
  gap_profiles            integrators' growth minus imprecise navigators', all levels
  retention               a learner's streets beyond the community's at the last day over its most
                          on any sampled day, mean over learners (1 = nothing forgotten)
  familiarity             legs-weighted familiarity of the learner's route, second half of the run
  unfamiliar_m            share of the learner's metres on unfamiliar streets, second half
  vs_shadow               learner route against its shadow's on the same legs, %, second half
  vs_shortest             learner route against the shortest path, %, second half
"""
import argparse
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np
import pandas as pd

DAYS = 120
AGENTS = 40
SEED = 20261401
BASE_SEEDS = [20261401, 20261402, 20261403, 20261404, 20261405]
NULL_SEEDS = [20261401, 20261402]

# (field, low, high, base). The base is the year runs' value.
PARAMETERS = [
    ("halfLife", 7.0, 28.0, 14.0),
    ("memoryThreshold", 0.25, 1.0, 0.5),
    ("consolidatedShare", 0.0, 0.5, 0.32),
    ("consolidatedHalfLife", 90.0, 730.0, 365.0),
    ("meaningfulnessGain", 0.0, 1.0, 0.5),
    ("uncertaintyPremium", 0.0, 0.5, 0.25),
    ("unfamiliarErrorMultiple", 1.0, 4.0, 3.0),
    ("awarenessThreshold", 0.05, 0.25, 0.1),
    ("discoveryProbability", 0.0, 0.15, 0.05),
]
BASE = {name: base for name, _, _, base in PARAMETERS}

FIXED = [
    "--cityName=Barcelona", f"--numAgents={AGENTS}", f"--days={DAYS}", "--jobs=1",
    "--stepDelayMs=0", "--exportHtmlDashboard=false", "--perceptionErrorSD=0.10",
    "--shadowPairs=true", "--knowledgeLevels=0,800", "--fixedPersona=FLEX", "--habitMode=NONE",
    "--familiarityPlanning=true", "--awareDestinations=true",
]

OUTCOMES = ["growth_new", "growth_res", "gap_profiles", "retention", "familiarity",
            "unfamiliar_m", "vs_shadow", "vs_shortest"]


# ------------------------------------------------------------------------------- design ----


def design(trajectories: int, levels: int = 4) -> pd.DataFrame:
    rng = np.random.default_rng(20261113)
    k = len(PARAMETERS)
    delta = levels / (2.0 * (levels - 1))
    grid = np.arange(levels) / (levels - 1)
    rows = []
    for t in range(trajectories):
        point = rng.choice(grid[grid <= 1.0 - delta + 1e-9], size=k)
        order = rng.permutation(k)
        points, changed = [point.copy()], [""]
        for j in order:
            up = point[j] + delta <= 1.0 + 1e-9
            point[j] += delta if up else -delta
            points.append(point.copy())
            changed.append(PARAMETERS[j][0])
        for i, (x, name) in enumerate(zip(points, changed)):
            params = {p: round(lo + xi * (hi - lo), 4) for (p, lo, hi, _), xi in zip(PARAMETERS, x)}
            rows.append(row(f"morris_t{t}_p{i}", SEED, params, trajectory=t, point=i, changed=name))
    for s in BASE_SEEDS:
        rows.append(row(f"base_s{s}", s, BASE))
    for s in NULL_SEEDS:
        rows.append(row(f"null_s{s}", s, BASE, learning=False))
    return pd.DataFrame(rows)


def row(run_id, seed, params, learning=True, trajectory=-1, point=-1, changed=""):
    return {"run_id": run_id, "seed": seed, "learning": learning, "trajectory": trajectory,
            "point": point, "changed": changed, "params": json.dumps(params)}


def arguments(r) -> list[str]:
    params = json.loads(r["params"])
    args = FIXED + [f"--{k}={v}" for k, v in params.items()]
    args += [f"--learningEnabled={str(bool(r['learning'])).lower()}", f"--seed={r['seed']}",
             f"--outputTag=morris_{r['run_id']}"]
    return args


def launcher(d: pd.DataFrame, overlay: str, runs: str, parallel: int) -> str:
    """A bash script that runs every row of the design, `parallel` at a time, base and null first."""
    order = pd.concat([d[d.trajectory < 0], d[d.trajectory >= 0]])
    lines = "\n".join(f"{r.run_id} " + " ".join(arguments(r)) for _, r in order.iterrows())
    return f"""#!/bin/bash
# Morris screen of the learning parameters, Barcelona, {AGENTS} learners, {DAYS} days. {len(d)} runs.
R={runs}
O={overlay}
J=/usr/local/software/java/jdk-21.0.6/bin/java
mkdir -p $R
cd /mnt/home/gabriele/PedSimCity
CP="$O:target/classes:$(cat cp.txt)"
one() {{
  id=$1; shift
  [ -f $R/$id.done ] && return 0
  t0=$(date +%s)
  $J -Xmx20g -Djava.util.concurrent.ForkJoinPool.common.parallelism=4 -cp "$CP" \\
    pedsim.learning.launcher.LearningLauncher --headless "$@" > $R/$id.log 2>&1
  rc=$?
  echo "$(date '+%d %H:%M:%S') $id rc=$rc $(( $(date +%s) - t0 ))s" >> $R/SUMMARY
  [ $rc -eq 0 ] && touch $R/$id.done
}}
export -f one
export R J CP
echo "$(date '+%d %H:%M:%S') START" >> $R/SUMMARY
cat <<'EOF' | xargs -P {parallel} -L 1 bash -c 'one "$@"' _
{lines}
EOF
echo "$(date '+%d %H:%M:%S') DONE" >> $R/SUMMARY
"""


# ------------------------------------------------------------------------------ collect ----

AGENT_LINE = re.compile(r"learning agents day (\d+):(.*)")
ENTRY = re.compile(r"(\d+):(INTEGRATOR|NON_INTEGRATOR|IMPRECISE):([\d.]+):(\d+)")
NUM = r"(-?[\d.]+|NaN)"
PAIRS = re.compile(
    rf"learning pairs day (\d+): level ([\d.]+) over \d+ pairs, (\d+) legs: learner route {NUM}% "
    rf"longer than its shadow's, learner {NUM}% and shadow {NUM}% longer than the shortest path.*?"
    rf"familiarity of the route: learner {NUM}% \({NUM}% of its metres on unfamiliar streets")


def num(text):
    return float("nan") if text == "NaN" else float(text)


def outcomes(log: Path) -> dict:
    agents = defaultdict(dict)  # day -> id -> (profile, level, beyond)
    pairs = []
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        m = AGENT_LINE.search(line)
        if m:
            for e in ENTRY.finditer(m[2]):
                agents[int(m[1])][int(e[1])] = (e[2], e[3], int(e[4]))
            continue
        m = PAIRS.search(line)
        if m:
            pairs.append((int(m[1]), int(m[3])) + tuple(num(m[i]) for i in range(4, 9)))
    if not agents:
        return {"last_day": 0}
    days = sorted(agents)
    last = days[-1]
    first_seen, peak = {}, defaultdict(int)
    for day in days:
        for aid, (_, _, beyond) in agents[day].items():
            first_seen.setdefault(aid, beyond)
            peak[aid] = max(peak[aid], beyond)
    growth = {aid: (prof, lvl, beyond - first_seen[aid])
              for aid, (prof, lvl, beyond) in agents[last].items()}

    def mean(values):
        values = list(values)
        return float(np.mean(values)) if values else float("nan")

    out = {
        "last_day": last,
        "learners": len(growth),
        "growth_new": mean(g for _, lvl, g in growth.values() if float(lvl) == 0.0),
        "growth_res": mean(g for _, lvl, g in growth.values() if float(lvl) > 1.0),
        "gap_profiles": mean(g for p, _, g in growth.values() if p == "INTEGRATOR")
        - mean(g for p, _, g in growth.values() if p == "IMPRECISE"),
        "retention": mean(agents[last][a][2] / peak[a] for a in agents[last] if peak[a] > 0),
    }
    half = [p for p in pairs if p[0] > last / 2 and p[1] > 0]
    legs = sum(p[1] for p in half)

    def weighted(i):
        good = [(p[1], p[i]) for p in half if not math.isnan(p[i])]
        w = sum(n for n, _ in good)
        return sum(n * v for n, v in good) / w if w else float("nan")

    out.update({"pair_legs": legs, "vs_shadow": weighted(2), "vs_shortest": weighted(3),
                "familiarity": weighted(5), "unfamiliar_m": weighted(6)})
    return out


def collect(d: pd.DataFrame, logdir: Path) -> pd.DataFrame:
    rows = []
    for _, r in d.iterrows():
        log = logdir / f"{r.run_id}.log"
        rows.append({"run_id": r.run_id, **(outcomes(log) if log.exists() else {"last_day": -1})})
    return pd.DataFrame(rows)


# ------------------------------------------------------------------------------ effects ----


def effects(d: pd.DataFrame, out: pd.DataFrame) -> pd.DataFrame:
    """mu*, mu and sigma of each parameter's elementary effects on each outcome, per unit of its
    range, beside the seed SD at the base point, the null arm and the base mean."""
    merged = d.merge(out, on="run_id")
    morris = merged[merged.trajectory >= 0]
    base = merged[merged.run_id.str.startswith("base_")]
    null = merged[merged.run_id.str.startswith("null_")]
    ranges = {p: hi - lo for p, lo, hi, _ in PARAMETERS}
    rows = []
    for outcome in OUTCOMES:
        found = defaultdict(list)
        for _, traj in morris.sort_values("point").groupby("trajectory"):
            traj = traj.reset_index(drop=True)
            for i in range(1, len(traj)):
                name = traj.loc[i, "changed"]
                step = (json.loads(traj.loc[i, "params"])[name]
                        - json.loads(traj.loc[i - 1, "params"])[name]) / ranges[name]
                y0, y1 = traj.loc[i - 1, outcome], traj.loc[i, outcome]
                if step and not (math.isnan(y0) or math.isnan(y1)):
                    found[name].append((y1 - y0) / step)
        for name, _, _, _ in PARAMETERS:
            v = np.array(found[name])
            rows.append({"outcome": outcome, "parameter": name, "n": len(v),
                         "mu_star": np.abs(v).mean() if len(v) else np.nan,
                         "mu": v.mean() if len(v) else np.nan,
                         "sigma": v.std(ddof=1) if len(v) > 1 else np.nan,
                         "base_mean": base[outcome].mean(), "seed_sd": base[outcome].std(ddof=1),
                         "null_mean": null[outcome].mean()})
    return pd.DataFrame(rows).sort_values(["outcome", "mu_star"], ascending=[True, False])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("design")
    a.add_argument("--trajectories", type=int, default=10)
    a.add_argument("--out", default="design.csv")
    a = sub.add_parser("launcher")
    a.add_argument("design")
    a.add_argument("--overlay", required=True)
    a.add_argument("--runs", required=True)
    a.add_argument("--parallel", type=int, default=14)
    a.add_argument("--out", default="run_morris.sh")
    a = sub.add_parser("collect")
    a.add_argument("design")
    a.add_argument("logdir")
    a.add_argument("--out", default="outcomes.csv")
    a = sub.add_parser("effects")
    a.add_argument("design")
    a.add_argument("outcomes")
    a.add_argument("--out", default="morris.csv")
    args = ap.parse_args(argv)

    if args.cmd == "design":
        d = design(args.trajectories)
        d.to_csv(args.out, index=False)
        print(f"{len(d)} runs -> {args.out}")
    elif args.cmd == "launcher":
        text = launcher(pd.read_csv(args.design), args.overlay, args.runs, args.parallel)
        Path(args.out).write_bytes(text.encode("utf-8"))
        print(f"-> {args.out}")
    elif args.cmd == "collect":
        o = collect(pd.read_csv(args.design), Path(args.logdir))
        o.to_csv(args.out, index=False)
        print(o.describe().T.to_string())
    else:
        e = effects(pd.read_csv(args.design), pd.read_csv(args.outcomes))
        e.to_csv(args.out, index=False)
        print(e.to_string(index=False))


if __name__ == "__main__":
    main()
