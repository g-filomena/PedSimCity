"""Latin hypercube over the learning parameters the Morris screen found to act, on Barcelona: the
design an emulator is fitted to once there is a target to calibrate against.

    python learning_lhs.py design   [--version 2] [--points 20] [--out lhs2/design.csv]
    python learning_lhs.py launcher lhs/design.csv --tree DIR --runs DIR [--parallel 10] [--out lhs/run_lhs.sh]
    python learning_lhs.py collect  lhs/design.csv LOGDIR [--out lhs/outcomes.csv]

Version 1 (27 Nov 2026, 40 points): the three factors the screen found to drive familiarity,
unfamiliar metres and route length (`uncertaintyPremium`, `unfamiliarErrorMultiple`,
`memoryThreshold`) and the two that act weakly on memory (`halfLife`, `meaningfulnessGain`), the
other four at the year runs' values. Kept as a sensitivity design.

Version 2 (30 Nov 2026, 20 points): `uncertaintyPremium` 0-0.5 and `consolidatedShare` 0.2-0.8, the
other seven fixed (`FIXED_V2`): see the protocol's *Changes before scoring*.

Two seeds at every point (common random numbers: the agents, homes and first days are the seed's),
and the base point on the screen's first three seeds.

Outcomes are learning_morris.py's, read from the day log.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from learning_morris import AGENTS, BASE, DAYS, FIXED, OUTCOMES, PARAMETERS, outcomes

VERSIONS = {
    1: {"factors": ["uncertaintyPremium", "unfamiliarErrorMultiple", "memoryThreshold", "halfLife",
                    "meaningfulnessGain"],
        "ranges": {name: (lo, hi) for name, lo, hi, _ in PARAMETERS},
        "fixed": {}, "lhs_seed": 20261127, "seeds": [20261501, 20261502], "prefix": "lhs"},
    2: {"factors": ["uncertaintyPremium", "consolidatedShare"],
        "ranges": {"uncertaintyPremium": (0.0, 0.5), "consolidatedShare": (0.2, 0.8)},
        "fixed": {"unfamiliarErrorMultiple": 1.0, "meaningfulnessGain": 0.0, "halfLife": 14.0,
                  "memoryThreshold": 0.5, "consolidatedHalfLife": 365.0,
                  "awarenessThreshold": 0.1, "discoveryProbability": 0.05},
        "lhs_seed": 20261130, "seeds": [20261701, 20261702], "prefix": "lhs2"},
}
BASE_SEEDS = [20261401, 20261402, 20261403]


def design(points: int, version: int = 2) -> pd.DataFrame:
    v = VERSIONS[version]
    factors, ranges = v["factors"], v["ranges"]
    base = {**BASE, **v["fixed"]}
    rng = np.random.default_rng(v["lhs_seed"])
    k = len(factors)
    unit = (rng.permuted(np.tile(np.arange(points), (k, 1)), axis=1).T
            + rng.random((points, k))) / points
    rows = []
    for i, x in enumerate(unit):
        params = {**base, **{f: round(ranges[f][0] + xi * (ranges[f][1] - ranges[f][0]), 4)
                             for f, xi in zip(factors, x)}}
        for s in v["seeds"]:
            rows.append(row(f"{v['prefix']}_p{i:02d}_s{s}", s, params, point=i))
    base_id = "base" if version == 1 else f"{v['prefix']}_base"
    for s in BASE_SEEDS:
        rows.append(row(f"{base_id}_s{s}", s, base, point=-1))
    return pd.DataFrame(rows)


def row(run_id, seed, params, point):
    return {"run_id": run_id, "seed": seed, "point": point, "params": json.dumps(params)}


def arguments(r) -> list[str]:
    params = json.loads(r["params"])
    return (FIXED + [f"--{k}={v}" for k, v in params.items()]
            + ["--learningEnabled=true", f"--seed={r['seed']}", f"--outputTag=lhs_{r['run_id']}"])


def launcher(d: pd.DataFrame, tree: str, runs: str, parallel: int) -> str:
    """A bash script that runs every row, `parallel` at a time, base runs first; resumable."""
    order = pd.concat([d[d.point < 0], d[d.point >= 0]])
    lines = "\n".join(f"{r.run_id} " + " ".join(arguments(r)) for _, r in order.iterrows())
    return f"""#!/bin/bash
# Learning hypercube, Barcelona, {AGENTS} learners, {DAYS} days, {len(d)} runs, from {tree}.
R={runs}
J=/usr/local/software/java/jdk-21.0.6/bin/java
mkdir -p $R
cd {tree}
CP="target/classes:$(cat cp.txt)"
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


def collect(d: pd.DataFrame, logdir: Path) -> pd.DataFrame:
    rows = []
    for _, r in d.iterrows():
        log = logdir / f"{r.run_id}.log"
        if log.exists():
            rows.append({"run_id": r.run_id, "seed": r.seed, "point": r.point,
                         **json.loads(r.params), **outcomes(log)})
    return pd.DataFrame(rows)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("design")
    a.add_argument("--version", type=int, default=2, choices=sorted(VERSIONS))
    a.add_argument("--points", type=int, default=20)
    a.add_argument("--out", default="lhs2/design.csv")
    a = sub.add_parser("launcher")
    a.add_argument("design")
    a.add_argument("--tree", required=True)
    a.add_argument("--runs", required=True)
    a.add_argument("--parallel", type=int, default=10)
    a.add_argument("--out", default="lhs/run_lhs.sh")
    a = sub.add_parser("collect")
    a.add_argument("design")
    a.add_argument("logdir")
    a.add_argument("--out", default="lhs/outcomes.csv")
    args = p.parse_args(argv)
    if args.cmd == "design":
        d = design(args.points, args.version)
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        d.to_csv(args.out, index=False)
        print(f"{len(d)} runs -> {args.out}")
    elif args.cmd == "launcher":
        Path(args.out).write_text(launcher(pd.read_csv(args.design), args.tree, args.runs,
                                           args.parallel), newline="\n")
        print(f"-> {args.out}")
    else:
        out = collect(pd.read_csv(args.design), Path(args.logdir))
        out.to_csv(args.out, index=False)
        print(out[["run_id"] + [o for o in OUTCOMES if o in out]].round(3).to_string(index=False))


if __name__ == "__main__":
    main()
