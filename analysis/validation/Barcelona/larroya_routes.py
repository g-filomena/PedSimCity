"""Larroya et al. 2023's home-to-school GPS tracks against the shortest path on the model's
Barcelona network: the same measures as learning_routes.py, for walkers on a route they walk daily.

    python larroya_routes.py EDGES_GPKG NODES_GPKG PROCESSED_DIR [--out tracks.csv]

A track is kept when at least 95% of its points lie within 50 m of a street of the network. It is
matched by the shortest path between the nodes nearest its first and last point over the streets
within a buffer of the track (25 m, widened to 40 and 60 m when that does not connect them); the
largest distance from a track point to the matched route is reported so bad matches can be seen.
Excess is matched length over the shortest path on the whole network, minus 1.
"""
import argparse
from pathlib import Path

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd
from shapely.geometry import LineString, MultiLineString
from shapely.ops import unary_union

BUFFERS = (25, 40, 60)


def graph(e):
    g = nx.Graph()
    for u, v, w, eid in zip(e.u, e.v, e.length, e.edgeID):
        if not g.has_edge(u, v) or g[u][v]["weight"] > w:
            g.add_edge(u, v, weight=w, eid=eid)
    return g


def match(track, e, g, a, b):
    for buf in BUFFERS:
        sub = e.iloc[e.sindex.query(track.buffer(buf), predicate="intersects")]
        h = graph(sub)
        if a in h and b in h:
            try:
                dist, p = nx.bidirectional_dijkstra(h, a, b, weight="weight")
                return buf, dist, p
            except nx.NetworkXNoPath:
                pass
    return None, np.nan, None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("edges")
    ap.add_argument("nodes")
    ap.add_argument("processed", type=Path)
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    e = gpd.read_file(args.edges)[["edgeID", "u", "v", "length", "geometry"]]
    n = gpd.read_file(args.nodes)[["nodeID", "geometry"]]
    g = graph(e)
    geom = dict(zip(e.edgeID, e.geometry))
    rows = []
    for f in sorted(args.processed.glob("*_processed.csv")):
        t = pd.read_csv(f).sort_values("time")
        pts = gpd.GeoSeries(gpd.points_from_xy(t.longitude, t.latitude), crs=4326).to_crs(e.crs)
        near = e.sindex.nearest(pts, return_distance=True, return_all=False)[1]
        inside = float((near <= 50).mean())
        row = {"track": f.stem.replace("_processed", ""), "school": f.stem.split("_")[1],
               "points": len(pts), "inside": inside,
               "gps_m": float(np.hypot(np.diff(pts.x), np.diff(pts.y)).sum())}
        if inside >= 0.95:
            a = int(n.nodeID.iloc[n.sindex.nearest(pts.iloc[[0]])[1][0]])
            b = int(n.nodeID.iloc[n.sindex.nearest(pts.iloc[[-1]])[1][0]])
            track = LineString(list(zip(pts.x, pts.y)))
            buf, walked, p = match(track, e, g, a, b)
            shortest, sp = nx.bidirectional_dijkstra(g, a, b, weight="weight") if a != b else (0, [a])
            if p:
                route = unary_union([geom[g[x][y]["eid"]] for x, y in zip(p, p[1:])])
                route_edges = {g[x][y]["eid"] for x, y in zip(p, p[1:])}
                short_edges = {g[x][y]["eid"] for x, y in zip(sp, sp[1:])}
                row.update(buffer=buf, walked_m=walked, shortest_m=shortest,
                           max_off_m=float(pts.distance(route).max()),
                           p90_off_m=float(np.quantile(pts.distance(route), 0.9)),
                           equal=route_edges == short_edges)
        rows.append(row)
    d = pd.DataFrame(rows)
    d["excess"] = d.walked_m / d.shortest_m - 1
    if args.out:
        d.to_csv(args.out, index=False)
    print(d.groupby("school").agg(tracks=("track", "size"), inside=("inside", lambda x: (x >= 0.95).sum()),
                                  matched=("walked_m", "count")).to_string())
    m = d.dropna(subset=["walked_m"])
    for label, f in [("all matched", m),
                     ("Bongiorno filter", m[(m.shortest_m >= 200) & (m.excess <= 0.8)]),
                     ("filter, p90 off-route <= 30 m", m[(m.shortest_m >= 200) & (m.excess <= 0.8) & (m.p90_off_m <= 30)])]:
        print(f"{label}: n={len(f)}, excess_total={f.walked_m.sum() / f.shortest_m.sum() - 1:.3f}, "
              f"median={f.excess.median():.3f}, equal_length={(f.excess <= 0.005).mean():.2f}, "
              f"equal_edges={f.equal.mean():.2f}, shortest median={f.shortest_m.median():.0f} m")


if __name__ == "__main__":
    main()
