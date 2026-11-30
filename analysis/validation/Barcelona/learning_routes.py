"""Learners' walked legs against the shortest path, leg by leg, from a run's trip_diagnostic.csv:
the measures the calibration targets are stated in.

    python learning_routes.py EDGES_GPKG RUN_OUTPUT_DIR RUN_LOG [--from-day 61] [--out legs.csv]

For each walked leg: its length (sum of the walked edges' `length`), the shortest path between its
first and last node on the whole network, the excess over it, and whether the walked edges are the
shortest path's. Learners' starting knowledge (0 or 800) comes from the run log's
`learning agents day` lines.

Summaries, per starting knowledge, over legs from `--from-day` on:
  excess_total   total walked metres over total shortest metres - 1, on legs whose shortest path is
                 200 m or more and whose excess is at most 80% (Bongiorno et al. 2021's filter)
  excess_median  median per-leg excess on the same legs
  equal_share    share of those legs that walk exactly the shortest path's edges
  equal_length   share of those legs within 0.5% of the shortest length (ties on a grid count)
  excess_all     total excess with no filter
"""
import argparse
import re
from pathlib import Path

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd

AGENT_LINE = re.compile(r"learning agents day \d+:(.*)")
ENTRY = re.compile(r"(\d+):(?:INTEGRATOR|NON_INTEGRATOR|IMPRECISE):([\d.]+):\d+")


def levels(log: Path) -> dict:
    out = {}
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        m = AGENT_LINE.search(line)
        if m:
            for e in ENTRY.finditer(m[1]):
                out[int(e[1])] = float(e[2])
    return out


def legs(edges_gpkg: str, run_dir: Path, log: Path, from_day: int) -> pd.DataFrame:
    e = gpd.read_file(edges_gpkg, ignore_geometry=True)[["edgeID", "u", "v", "length"]]
    length = dict(zip(e.edgeID, e.length))
    g = nx.Graph()
    for u, v, w, eid in zip(e.u, e.v, e.length, e.edgeID):
        if not g.has_edge(u, v) or g[u][v]["weight"] > w:
            g.add_edge(u, v, weight=w, eid=eid)
    t = pd.read_csv(run_dir / "trip_diagnostic.csv")
    t = t[t.leg == "walk"].copy()
    t["day"] = t.start_time.str.extract(r"Day(\d+)").astype(int)
    t = t[t.day >= from_day]
    lvl = levels(log)
    rows = []
    for r in t.itertuples():
        nodes = r.nodes_walked.split(";")
        walked = [int(x) for x in str(r.edges_walked).split(";") if x]
        if not walked:
            continue
        try:
            dist, p = nx.bidirectional_dijkstra(g, int(nodes[0]), int(nodes[-1]), weight="weight")
        except (nx.NetworkXNoPath, nx.NodeNotFound):
            continue
        shortest_edges = {g[a][b]["eid"] for a, b in zip(p, p[1:])}
        rows.append({"agent": r.agent_id, "day": r.day, "level": lvl.get(r.agent_id),
                     "walked_m": sum(length[x] for x in walked), "distance_m": r.distance_m,
                     "shortest_m": dist, "equal": set(walked) == shortest_edges})
    d = pd.DataFrame(rows)
    d["excess"] = d.walked_m / d.shortest_m - 1
    return d


def summary(d: pd.DataFrame) -> pd.DataFrame:
    out = []
    for level, g in d.groupby("level"):
        f = g[(g.shortest_m >= 200) & (g.excess <= 0.8)]
        out.append({"level": level, "legs": len(g), "legs_filtered": len(f),
                    "excess_total": f.walked_m.sum() / f.shortest_m.sum() - 1,
                    "excess_median": f.excess.median(), "equal_share": f.equal.mean(),
                    "equal_length": (f.excess <= 0.005).mean(),
                    "excess_all": g.walked_m.sum() / g.shortest_m.sum() - 1,
                    "walked_vs_logged": float(np.median(g.walked_m / g.distance_m))})
    return pd.DataFrame(out)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("edges")
    p.add_argument("run_dir", type=Path)
    p.add_argument("log", type=Path)
    p.add_argument("--from-day", type=int, default=61)
    p.add_argument("--out")
    a = p.parse_args(argv)
    d = legs(a.edges, a.run_dir, a.log, a.from_day)
    if a.out:
        d.to_csv(a.out, index=False)
    print(summary(d).round(4).to_string(index=False))


if __name__ == "__main__":
    main()
