"""Can Vodafone see the night route-choice parameters? Model effects against seed and week-to-week noise: an exploratory analysis after Validation.

The night parameters act on which streets are walked after dark. If Vodafone can identify them, a
change in a parameter must move a Vodafone measure by more than the model's seed noise and more
than the observed measure moves from one week to the next. Two cell-level measures are added to
the women's change after dark (M3) and the centre ratio (M4), on the cells of each season that have
street and an observed value, split into thirds by the length-weighted mean lux of their streets:

    lux_women   women's change after dark (night share minus day share) in the dimmest third of
                cells, minus the same in the brightest third
    lux_total   ln(night / day presence) in the dimmest third minus the same in the brightest third

Observed values come from the daily Vodafone tables (gender passing for women and men, dwell 0-30
for the totals), summed per week of seven days inside each season's window; weeks with fewer than
seven days are dropped. A suppressed count (`*`, 1-14) is taken as 7.5 and an absent one as 0, so a
weak cell counts in every week rather than dropping out of the weeks where it was suppressed. Simulated values come from the edge volumes of the runs, as night_score.py
aggregates them.

    python night_identifiability.py observed geometry.pkl --gender <gpass dir> --dwell <dwell dir> --out observed_weeks.csv
    python night_identifiability.py model geometry.pkl --runs raw/<stage>/PedSimCityNight --sets sets.csv --out <csv>
    python night_identifiability.py report --observed observed_weeks.csv --noise noise.csv --morris morris.csv \\
        --validation validation.csv --out <new directory>

``report`` writes ``effects.csv`` (each factor's Morris effect per step, mu* x 2/3, against the seed SD
and the observed week-to-week SD), ``validation.csv`` (default and calibrated per season against the
whole window and its weeks) and ``summary.txt``.
"""

from __future__ import annotations

import argparse
import pickle
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from night_score import (  # noqa: E402
    BAND_KEYS, CENTRE_M, DAY_BANDS, HOUR_BAND, NIGHT_BANDS, RING_M, month_volume)

SEASONS = {"autumn": ("2025-10-15", "2025-11-15"), "winter": ("2026-01-15", "2026-02-15"),
           "spring": ("2026-04-01", "2026-04-30"), "summer": ("2026-07-01", "2026-07-31")}
MEASURES = ["women_change", "lux_women", "lux_total", "centre_day", "centre_night"]
API_BAND = {b: b.replace("_", "-") for b in BAND_KEYS}
SUPPRESSED = 7.5  # Vodafone writes `*` for a count of 1-14 and leaves an absent combination empty (0)


def cell_frame(geo: dict, season: str) -> pd.DataFrame:
    """The season's cells with street and an observed value: lux third and centre / ring."""
    obs = geo["obs"][season]
    street = geo["street_m"][geo["street_m"] > 0]
    observed = obs[[f"passing_{b}" for b in BAND_KEYS]].sum(axis=1, min_count=1)
    cells = street.index.intersection(observed[observed > 0].index)
    pieces = geo["pieces"].merge(geo["edges"][["edgeID", "mean_lux"]], on="edgeID").dropna(subset=["mean_lux"])
    pieces["wl"] = pieces.wm * pieces.mean_lux
    sums = pieces.groupby("quadkey")[["wl", "wm"]].sum()
    lux = (sums.wl / sums.wm).reindex(cells)
    frame = pd.DataFrame({"lux": lux}).dropna()
    frame["third"] = pd.qcut(frame.lux, 3, labels=["dim", "mid", "bright"])
    d = geo["distance"].reindex(frame.index)
    frame["zone"] = np.where(d < CENTRE_M, "centre", np.where((d >= RING_M[0]) & (d < RING_M[1]), "ring", ""))
    return frame


def measures(cells: pd.DataFrame, women: pd.DataFrame, men: pd.DataFrame, total: pd.DataFrame) -> dict:
    """The five measures from per-cell band sums (cells x BAND_KEYS); `total` may differ from women + men."""
    women, men, total = (x.reindex(cells.index).fillna(0.0) for x in (women, men, total))
    def share(rows, bands):
        w, m = np.nansum(women.loc[rows, bands].values), np.nansum(men.loc[rows, bands].values)
        return w / (w + m)
    def change(rows):
        return share(rows, NIGHT_BANDS) - share(rows, DAY_BANDS)
    def log_ratio(rows):
        return np.log(np.nansum(total.loc[rows, NIGHT_BANDS].values) / np.nansum(total.loc[rows, DAY_BANDS].values))
    dim, bright = cells.index[cells.third == "dim"], cells.index[cells.third == "bright"]
    out = {"women_change": change(cells.index), "lux_women": change(dim) - change(bright),
           "lux_total": log_ratio(dim) - log_ratio(bright)}
    for group, bands in (("day", DAY_BANDS), ("night", NIGHT_BANDS)):
        per_cell = total[bands].sum(axis=1, min_count=1)
        out[f"centre_{group}"] = float(per_cell[cells.zone == "centre"].mean() / per_cell[cells.zone == "ring"].mean())
    return out


# ------------------------------------------------------------------------------ observed ----

def read_days(folder: Path, prefix: str) -> pd.DataFrame:
    frames = [pd.read_csv(f, dtype={"quadkey": str}) for f in sorted(folder.glob(f"{prefix}_*.csv"))]
    raw = pd.concat(frames, ignore_index=True)
    values = (raw.drop(columns=["date", "quadkey"]).replace("*", SUPPRESSED)
              .apply(pd.to_numeric, errors="coerce").fillna(0.0))
    return pd.concat([raw[["date", "quadkey"]], values], axis=1)


def observed(geometry: Path, gender: Path, dwell: Path, out: Path) -> None:
    with open(geometry, "rb") as handle:
        geo = pickle.load(handle)
    g, d = read_days(gender, "gpass"), read_days(dwell, "dwell")
    rows = []
    for season, (start, end) in SEASONS.items():
        cells = cell_frame(geo, season)
        days = pd.date_range(start, end).strftime("%Y-%m-%d")
        week_of = {day: i // 7 for i, day in enumerate(days)}
        for week in sorted(set(week_of.values())) + ["all"]:
            chosen = [day for day in days if week == "all" or week_of[day] == week]
            gw, dw = g[g.date.isin(chosen)], d[d.date.isin(chosen)]
            n_days = gw.date.nunique()
            if week != "all" and n_days < 7:
                continue
            def band_sums(frame, column):
                cols = {f"{column}_{API_BAND[b]}": b for b in BAND_KEYS}
                return frame.groupby("quadkey")[list(cols)].sum().rename(columns=cols)
            women, men = band_sums(gw, "genderpass_F"), band_sums(gw, "genderpass_M")
            total = band_sums(dw, "dwellday_0-30")
            rows.append({"season": season, "week": week, "days": n_days,
                         "first": min(chosen), **measures(cells, women, men, total)})
    table = pd.DataFrame(rows)
    table.to_csv(out, index=False)
    print(table.round(4).to_string())


# --------------------------------------------------------------------------------- model ----

def model(geometry: Path, runs: Path, sets: Path, out: Path) -> None:
    with open(geometry, "rb") as handle:
        geo = pickle.load(handle)
    design = pd.read_csv(sets, dtype={"sun": str}).fillna({"sun": ""})
    cells = {s: cell_frame(geo, s) for s in design.season.unique()}
    rows = []
    for row in design.itertuples(index=False):
        try:
            volume = month_volume(runs, row.wed, row.sun or None)
        except FileNotFoundError as missing:
            print(f"{row.set_id}: skipped, {missing.filename} not found")
            continue
        volume = volume.assign(band=volume.hour.map(HOUR_BAND))
        per = {}
        for kind, short in (("vuln_count", "women"), ("norm_count", "men")):
            edge_band = volume.pivot_table(index="edgeID", columns="band", values=kind, aggfunc="sum",
                                           fill_value=0).reindex(columns=BAND_KEYS, fill_value=0.0)
            joined = geo["pieces"].join(edge_band, on="edgeID").fillna(0.0)
            joined[BAND_KEYS] = joined[BAND_KEYS].mul(joined.wm, axis=0)
            per[short] = joined.groupby("quadkey")[BAND_KEYS].sum()
        rows.append({**row._asdict(), **measures(cells[row.season], per["women"], per["men"],
                                                  per["women"] + per["men"])})
        print(f"{row.set_id}: done", flush=True)
    pd.DataFrame(rows).to_csv(out, index=False)


# -------------------------------------------------------------------------------- report ----

def report(observed_csv: Path, noise_csv: Path, morris_csv: Path, validation_csv: Path, out: Path) -> None:
    from night_sweep import morris_effects
    out.mkdir(parents=True)
    obs = pd.read_csv(observed_csv)
    weeks = obs[obs.week != "all"]
    whole = obs[obs.week == "all"].set_index("season")
    week_sd = weeks.groupby("season")[MEASURES].std(ddof=1)
    n_weeks = weeks.groupby("season").size()

    noise = pd.read_csv(noise_csv)
    noise = noise[noise.set_id.str.contains("_p20_")]
    seed_sd = noise[MEASURES].std(ddof=1)

    morris = pd.read_csv(morris_csv)
    eff = morris_effects(morris, MEASURES)
    eff["per_step"] = eff.mu_star * 2 / 3
    eff["over_seed_sd"] = eff.per_step / eff.metric.map(seed_sd)
    eff["over_week_sd"] = eff.per_step / eff.metric.map(week_sd.loc["winter"])
    eff.to_csv(out / "effects.csv", index=False)

    val = pd.read_csv(validation_csv)
    v = val.groupby(["season", "arm"])[MEASURES].agg(["mean", "std"])
    v.columns = [f"{m}_{s}" for m, s in v.columns]
    v = v.reset_index()
    for m in MEASURES:
        v[f"{m}_obs"] = v.season.map(whole[m])
        v[f"{m}_obs_week_sd"] = v.season.map(week_sd[m])
    v.to_csv(out / "validation.csv", index=False)

    lines = ["Observed, per season: whole window and the SD between its full weeks (n weeks)"]
    for season in SEASONS:
        if season not in whole.index:
            continue
        lines.append(f"  {season} ({n_weeks.get(season, 0)} weeks): " + ", ".join(
            f"{m} {whole.loc[season, m]:.4f} (week SD {week_sd.loc[season, m]:.4f})" for m in MEASURES))
    lines += ["", "Model seed SD (Variability, winter Wednesday, 20%): " + ", ".join(
        f"{m} {seed_sd[m]:.4f}" for m in MEASURES), "",
        "Morris effect per step (mu* x 2/3) over seed SD and over the observed winter week SD:"]
    for m in MEASURES:
        e = eff[eff.metric == m].sort_values("per_step", ascending=False)
        lines.append(f"  {m}:")
        for r in e.itertuples():
            lines.append(f"    {r.factor:22s} {r.per_step:.4f}  seed x{r.over_seed_sd:5.1f}  week x{r.over_week_sd:5.1f}")
    lines += ["", "Validation, mean over seeds (SD) against observed (week SD):"]
    for r in v.itertuples():
        lines.append(f"  {r.season:7s} {r.arm:10s} " + ", ".join(
            f"{m} {getattr(r, m + '_mean'):.4f} ({getattr(r, m + '_std'):.4f}) obs {getattr(r, m + '_obs'):.4f} "
            f"({getattr(r, m + '_obs_week_sd'):.4f})" for m in MEASURES))
    summary = "\n".join(lines)
    (out / "summary.txt").write_text(summary + "\n")
    print(summary)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    o = sub.add_parser("observed")
    o.add_argument("geometry", type=Path)
    o.add_argument("--gender", type=Path, required=True)
    o.add_argument("--dwell", type=Path, required=True)
    o.add_argument("--out", type=Path, required=True)
    m = sub.add_parser("model")
    m.add_argument("geometry", type=Path)
    m.add_argument("--runs", type=Path, required=True)
    m.add_argument("--sets", type=Path, required=True)
    m.add_argument("--out", type=Path, required=True)
    r = sub.add_parser("report")
    for name in ("observed", "noise", "morris", "validation"):
        r.add_argument(f"--{name}", type=Path, required=True)
    r.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.cmd == "observed":
        observed(args.geometry, args.gender, args.dwell, args.out)
    elif args.cmd == "model":
        model(args.geometry, args.runs, args.sets, args.out)
    else:
        report(args.observed, args.noise, args.morris, args.validation, args.out)


if __name__ == "__main__":
    main()
