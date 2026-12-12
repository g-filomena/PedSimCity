"""Walking segments from OpenStreetMap's public GPS traces against the routes the model's costs give between the same ends.

    python osm_routes.py LIT_EDGES_GPKG NODES_GPKG OSM_DIR --out <new directory>

OSM_DIR holds ``walk_segments.csv`` and ``walk_points.csv.gz`` from
PedSimCity-observed/torino_osm_tracks. Segments with suspect timestamps and those across sunset are
left out. A segment is matched to the network as in Barcelona/larroya_routes.py: the shortest path
between the nodes nearest its first and last fix, over the streets within 25 m of the trace (40, 60 m
when that does not connect them). It is kept when 95% of its fixes are within 50 m of a street, its
ends are 200 m apart on the network, and 90% of its fixes lie within 30 m of the matched route.

Between the same two nodes, four routes on the whole network:

- ``shortest``    length;
- ``angular``     least chord deflection, the first street free, ties to the shorter (as
                  DijkstraAngularChange);
- ``night_v``     NightRouteCost at the vulnerable weights: length x (1 + 1.0 darkness(lux)) x
                  (1 + 1.0 on park or waterside streets);
- ``night_nv``    the same at the non-vulnerable weights, 0.5 and 0.5.

darkness(lux) = 1 - ln(1 + lux) / ln(1 + R), clipped to [0, 1], with R = 17.45 lx, the middle of the
drawn reassurance range (8.9-26). The empty-street and enclosure terms are left out: one needs a run's
occupancy, the other has no effect on routes in the Sensitivity screen. Lux is each street's
``mean_lux`` from today's lighting layer, whatever the year of the trace.

Per segment: excess length of the matched route over the shortest, the share of the matched route's
length each alternative shares (edges in common), and the shares of the matched and the shortest
route under 5 and 10 lx and on park or waterside streets. Day and dark are compared with a bootstrap
over traces, since one trace gives several segments.

Writes ``segments.csv`` and ``summary.txt``.
"""

from __future__ import annotations

import argparse
import heapq
from pathlib import Path

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd
from shapely.geometry import LineString

BUFFERS = (25, 40, 60)
REASSURANCE_LUX = (8.9 + 26.0) / 2
WEIGHTS = {"night_v": (1.0, 1.0), "night_nv": (0.5, 0.5)}
ROUTES = ["shortest", "angular", *WEIGHTS]


def graph(e: pd.DataFrame, weight: str = "length") -> nx.Graph:
    g = nx.Graph()
    for u, v, w, length, eid in zip(e.u, e.v, e[weight], e.length, e.edgeID):
        if not g.has_edge(u, v) or g[u][v]["length"] > length:
            g.add_edge(u, v, weight=w, length=length, eid=eid)
    return g


def match(trace: LineString, e: gpd.GeoDataFrame, a: int, b: int):
    for buf in BUFFERS:
        h = graph(e.iloc[e.sindex.query(trace.buffer(buf), predicate="intersects")])
        if a in h and b in h:
            try:
                return buf, nx.bidirectional_dijkstra(h, a, b, weight="weight")[1]
            except nx.NetworkXNoPath:
                pass
    return None, None


def edges_of(g: nx.Graph, path) -> list[int]:
    return [g[x][y]["eid"] for x, y in zip(path, path[1:])]


class Angular:
    """Least total chord deflection on the primal graph, the state a street walked in one direction."""

    def __init__(self, g: nx.Graph, geometry: dict):
        self.g = g
        self.bearing = {}
        for u, v, d in g.edges(data=True):
            line = geometry[d["eid"]]
            (x0, y0), (x1, y1) = line.coords[0], line.coords[-1]
            start = (x0, y0)
            fwd = np.degrees(np.arctan2(y1 - y0, x1 - x0))
            # the chord read from u to v: the geometry may run either way
            pu = np.array(g.nodes[u]["xy"])
            if np.hypot(*(pu - np.array(start))) > np.hypot(*(pu - np.array((x1, y1)))):
                fwd = (fwd + 180) % 360
            self.bearing[(u, v)] = fwd
            self.bearing[(v, u)] = (fwd + 180) % 360

    def route(self, a: int, b: int) -> list[int] | None:
        best, queue = {}, []
        for v in self.g[a]:
            state = (a, v)
            cost = (0.0, self.g[a][v]["length"])
            best[state] = (cost, None)
            heapq.heappush(queue, (cost, state))
        done = set()
        while queue:
            cost, (u, v) = heapq.heappop(queue)
            if (u, v) in done:
                continue
            done.add((u, v))
            if v == b:
                path, state = [v], (u, v)
                while state is not None:
                    path.append(state[0])
                    state = best[state][1]
                return path[::-1]
            for w in self.g[v]:
                if w == u:
                    continue
                turn = abs((self.bearing[(v, w)] - self.bearing[(u, v)] + 180) % 360 - 180)
                new = (cost[0] + turn, cost[1] + self.g[v][w]["length"])
                if (v, w) not in best or new < best[(v, w)][0]:
                    best[(v, w)] = (new, (u, v))
                    heapq.heappush(queue, (new, (v, w)))
        return None


def shares(edges: list[int], e: pd.DataFrame) -> dict:
    x = e.loc[edges]
    total = x.length.sum()
    return {"length": total,
            "under5": x.length[x.mean_lux < 5].sum() / total,
            "under10": x.length[x.mean_lux < 10].sum() / total,
            "parkwater": x.length[x.parkwater].sum() / total}


def bootstrap(d: pd.DataFrame, column: str, draws: int = 2000, seed: int = 20261202) -> tuple:
    """Mean of column per light, and the dark-minus-light difference, resampling traces."""
    rng = np.random.default_rng(seed)
    groups = {k: g for k, g in d.groupby("trace")}
    keys = np.array(list(groups))
    diffs = []
    for _ in range(draws):
        s = pd.concat([groups[k] for k in rng.choice(keys, len(keys))])
        m = s.groupby("light")[column].mean()
        diffs.append(m.get("dark", np.nan) - m.get("light", np.nan))
    m = d.groupby("light")[column].mean()
    return m.get("light", np.nan), m.get("dark", np.nan), np.nanquantile(diffs, [0.025, 0.975])


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("edges")
    ap.add_argument("nodes")
    ap.add_argument("osm", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True)

    e = gpd.read_file(args.edges)[["edgeID", "u", "v", "length", "mean_lux", "w_parks", "a_rivers", "geometry"]]
    e["parkwater"] = (e.w_parks.astype(str) != "[]") | (e.a_rivers.astype(str) != "[]")
    dark = (1 - np.log1p(e.mean_lux.clip(lower=0)) / np.log1p(REASSURANCE_LUX)).clip(0, 1)
    for name, (wd, wp) in WEIGHTS.items():
        e[name] = e.length * (1 + wd * dark) * (1 + wp * e.parkwater)
    n = gpd.read_file(args.nodes)[["nodeID", "geometry"]]
    by_id = e.set_index("edgeID")
    geometry = dict(zip(e.edgeID, e.geometry))
    graphs = {"shortest": graph(e)}
    graphs.update({name: graph(e, name) for name in WEIGHTS})
    g = graphs["shortest"]
    for node, p in zip(n.nodeID, n.geometry):
        if node in g:
            g.nodes[node]["xy"] = (p.x, p.y)
    angular = Angular(g, geometry)

    seg = pd.read_csv(args.osm / "walk_segments.csv")
    seg = seg[~seg.flagged_time & seg.light.isin(["light", "dark"])]
    pts = pd.read_csv(args.osm / "walk_points.csv.gz")
    pts = pts[pts.segment.isin(seg.segment)]

    rows = []
    for s in seg.itertuples():
        p = pts[pts.segment == s.segment].sort_values("t_utc")
        xy = gpd.GeoSeries(gpd.points_from_xy(p.lon, p.lat), crs=4326).to_crs(e.crs)
        row = {"segment": s.segment, "trace": s.trace, "year": s.year, "local_hour": s.local_hour,
               "light": s.light, "fixes": len(xy)}
        near = e.sindex.nearest(xy, return_distance=True, return_all=False)[1]
        row["inside"] = float((near <= 50).mean())
        a = int(n.nodeID.iloc[n.sindex.nearest(xy.iloc[[0]])[1][0]])
        b = int(n.nodeID.iloc[n.sindex.nearest(xy.iloc[[-1]])[1][0]])
        if row["inside"] < 0.95 or a == b:
            rows.append(row)
            continue
        buf, path = match(LineString(list(zip(xy.x, xy.y))), e, a, b)
        if path is None:
            rows.append(row)
            continue
        walked = edges_of(g, path)
        route_line = by_id.geometry.loc[walked].union_all()
        row.update(buffer=buf, p90_off_m=float(np.quantile(xy.distance(route_line), 0.9)))
        ws = shares(walked, by_id)
        row.update({f"walked_{k}": v for k, v in ws.items()})
        for name in ROUTES:
            alt = angular.route(a, b) if name == "angular" else \
                nx.bidirectional_dijkstra(graphs[name], a, b, weight="weight")[1]
            alt_edges = edges_of(g, alt)
            common = by_id.length.loc[sorted(set(alt_edges) & set(walked))].sum()
            row[f"overlap_{name}"] = common / ws["length"]
            sh = shares(alt_edges, by_id)
            row[f"{name}_length"] = sh["length"]
            if name == "shortest":
                row.update({f"shortest_{k}": v for k, v in sh.items() if k != "length"})
        row["excess"] = ws["length"] / row["shortest_length"] - 1
        rows.append(row)

    d = pd.DataFrame(rows)
    d.to_csv(args.out / "segments.csv", index=False)
    kept = d[(d.p90_off_m <= 30) & (d.shortest_length >= 200)].copy()
    for k in ("under5", "under10", "parkwater"):
        kept[f"gain_{k}"] = kept[f"shortest_{k}"] - kept[f"walked_{k}"]

    lines = [f"segments: {len(d)}; on the network (95% within 50 m): {(d.inside >= 0.95).sum()}; "
             f"matched: {d.excess.notna().sum()}; kept (p90 off-route <= 30 m, shortest >= 200 m): {len(kept)}",
             "kept by light: " + ", ".join(f"{k} {v} segments from {kept[kept.light == k].trace.nunique()} traces"
                                           for k, v in kept.light.value_counts().items()), ""]
    for light, x in kept.groupby("light"):
        lines.append(f"{light}: excess total {x.walked_length.sum() / x.shortest_length.sum() - 1:.3f}, "
                     f"median {x.excess.median():.3f}, walked = shortest (within 0.5%) {(x.excess <= 0.005).mean():.2f}")
        lines.append("  mean overlap with the walked route: " + ", ".join(
            f"{r} {x[f'overlap_{r}'].mean():.3f}" for r in ROUTES))
        best = x[[f"overlap_{r}" for r in ROUTES]].idxmax(axis=1).str.replace("overlap_", "")
        lines.append("  closest route (ties to the first listed): " + ", ".join(
            f"{r} {(best == r).sum()}" for r in ROUTES))
        lines.append("  walked vs shortest, share under 10 lx: "
                     f"{x.walked_under10.mean():.3f} vs {x.shortest_under10.mean():.3f}; under 5 lx: "
                     f"{x.walked_under5.mean():.3f} vs {x.shortest_under5.mean():.3f}; park or water: "
                     f"{x.walked_parkwater.mean():.3f} vs {x.shortest_parkwater.mean():.3f}")
    lines += ["", "dark minus light, bootstrap over traces (95%):"]
    for column in ["excess", *[f"overlap_{r}" for r in ROUTES], "gain_under10", "gain_under5", "gain_parkwater"]:
        lo_light, lo_dark, ci = bootstrap(kept, column)
        lines.append(f"  {column}: light {lo_light:.3f}, dark {lo_dark:.3f}, difference "
                     f"{lo_dark - lo_light:+.3f} [{ci[0]:+.3f}, {ci[1]:+.3f}]")
    summary = "\n".join(lines)
    (args.out / "summary.txt").write_text(summary + "\n")
    print(summary)


if __name__ == "__main__":
    main()
