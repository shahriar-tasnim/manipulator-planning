#!/usr/bin/env python3
"""Benchmark every planner on every scene over several random seeds.

Writes results/benchmark.csv (one row per run), results/summary.md and
results/benchmark.png.

Examples:
    python scripts/benchmark.py                       # everything, 10 seeds
    python scripts/benchmark.py --scenes window --planners rrt_connect,lazy_prm --trials 20
    python scripts/benchmark.py --plot-only           # re-plot an existing CSV
"""
import argparse
import csv
import math
import sys
import time
from multiprocessing import Pool
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mpbench  # noqa: E402,F401
import numpy as np  # noqa: E402

from mpbench.planners import PLANNERS  # noqa: E402
from mpbench.scenes import SCENES  # noqa: E402
from mpbench.stats import fmt_ci  # noqa: E402

ORDER = ["rrt", "rrt_connect", "rrt_star", "informed_rrt_star", "prm", "lazy_prm", "stomp",
         "rrt_connect_stomp", "dijkstra", "astar", "weighted_astar"]
FIELDS = ["scene", "robot", "planner", "seed", "success", "time_to_first", "total_time",
          "collision_checks", "nodes", "raw_length", "first_length", "shortcut_length",
          "raw_ee_length", "shortcut_ee_length", "raw_min_clearance", "raw_waypoints",
          "shortcut_time", "duration"]

_scenes = {}


def _job(args):
    scene_name, robot, planner, seed, time_limit, refine = args
    from mpbench.pipeline import run
    from mpbench.scenes import load_scene
    key = (scene_name, robot)
    if key not in _scenes:
        _scenes[key] = load_scene(scene_name, robot)
    params = {"refine_time": refine} if "rrt_star" in planner else {}
    out = run(_scenes[key], planner, seed=seed, time_limit=time_limit,
              do_shortcut=True, do_execute=False, params=params)
    return {k: out.metrics.get(k, "") for k in FIELDS}


def run_benchmark(args):
    # planners without randomness (grid search) give the same result for every seed: run once
    jobs = [(s, args.robot, p, seed, args.time_limit, args.refine_time)
            for s in args.scenes for p in args.planners
            for seed in range(1 if getattr(PLANNERS[p], "deterministic", False) else args.trials)]
    print(f"{len(jobs)} runs on {args.jobs} worker(s), time limit {args.time_limit}s ...")
    rows, t0 = [], time.time()
    with Pool(args.jobs) as pool:
        for i, row in enumerate(pool.imap_unordered(_job, jobs), 1):
            rows.append(row)
            ok = "ok " if row["success"] else "FAIL"
            t = row["time_to_first"]
            print(f"[{i:3d}/{len(jobs)}] {row['scene']:9s} {row['planner']:18s} seed {row['seed']:2d} "
                  f"{ok} {t if t == math.inf else round(t, 3)}s  ({time.time() - t0:.0f}s elapsed)", flush=True)
    rows.sort(key=lambda r: (args.scenes.index(r["scene"]), ORDER.index(r["planner"])
                             if r["planner"] in ORDER else 99, r["seed"]))
    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / "benchmark.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    return rows


def load_csv(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            for k, v in r.items():
                if k in ("scene", "robot", "planner"):
                    continue
                if k == "success":
                    r[k] = v == "True"
                else:
                    r[k] = float(v) if v not in ("", None) else float("nan")
            rows.append(r)
    return rows


def summarise(rows):
    stats = {}
    for r in rows:
        stats.setdefault((r["scene"], r["planner"]), []).append(r)
    out = {}
    for key, rs in stats.items():
        ok = [r for r in rs if r["success"]]

        def q(field, rs=ok):
            v = np.array([r[field] for r in rs], float)
            v = v[np.isfinite(v)]
            return (np.median(v), np.percentile(v, 25), np.percentile(v, 75)) if len(v) else (np.nan,) * 3

        out[key] = dict(n=len(rs), n_ok=len(ok), success=len(ok) / len(rs),
                        t=q("time_to_first"), raw=q("raw_length"), short=q("shortcut_length"),
                        checks=q("collision_checks"), ee=q("shortcut_ee_length"))
    return out


def write_summary(summary, scenes, planners, path, meta):
    lines = [f"# Benchmark summary\n\n{meta}\n",
             "Medians over successful runs. Path lengths are joint-space (rad); "
             "`raw` is the planner's own output, `shortcut` after 300 shortcutting iterations. "
             "`95% CI` is the Wilson interval for the success rate.\n"]
    for s in scenes:
        lines.append(f"\n## {s}\n")
        lines.append("| planner | success | 95% CI | time to first path | raw length | shortcut length | collision checks |")
        lines.append("|---|---:|---:|---:|---:|---:|---:|")
        for p in planners:
            st = summary.get((s, p))
            if st is None:
                continue
            if st["n_ok"] == 0:
                lines.append(f"| {p} | 0/{st['n']} | {fmt_ci(0, st['n'])} | – | – | – | – |")
                continue
            t = st["t"][0]
            ts = f"{t * 1000:.0f} ms" if t < 1 else f"{t:.2f} s"
            lines.append(f"| {p} | {st['n_ok']}/{st['n']} | {fmt_ci(st['n_ok'], st['n'])} | {ts} | {st['raw'][0]:.2f} | "
                         f"{st['short'][0]:.2f} | {st['checks'][0]:,.0f} |")
    det = [p for p in planners if getattr(PLANNERS.get(p), "deterministic", False)]
    if det:
        lines.append(f"\n{', '.join(det)}: no randomness, so one run per scene instead of one per seed.")
    Path(path).write_text("\n".join(lines) + "\n")


def plot(summary, scenes, planners, path, meta):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
    C1, C2 = "#257de0", "#f47230"          # series-1 (raw / main), series-2 (shortcut)
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK, "text.color": INK,
                         "axes.titlesize": 10, "axes.titleweight": "bold"})
    cols = ["Success rate", "Time to first path (s, log)", "Joint path length (rad)",
            "Collision checks (log)"]
    fig, axes = plt.subplots(len(scenes), 4, figsize=(15, 2.1 + 2.0 * len(scenes)),
                             sharey=True, sharex="col", squeeze=False)
    y = np.arange(len(planners))[::-1]
    for i, s in enumerate(scenes):
        for j in range(4):
            ax = axes[i, j]
            ax.set_yticks(y)
            ax.set_yticklabels(planners)
            ax.grid(axis="x", color=GRID, lw=0.8)
            ax.set_axisbelow(True)
            for sp in ("top", "right", "left"):
                ax.spines[sp].set_visible(False)
            ax.tick_params(axis="y", length=0)
            if i == 0:
                ax.set_title(cols[j], loc="left", pad=10)
            if j == 0:
                ax.set_ylabel(s, fontsize=11, fontweight="bold", color=INK, labelpad=12)
        for k, p in enumerate(planners):
            st = summary.get((s, p))
            if st is None:
                continue
            yy = y[k]
            ax = axes[i, 0]
            ax.barh(yy, st["success"] * 100, height=0.6, color=C1)
            ax.text(st["success"] * 100 + 2, yy, f"{st['n_ok']}/{st['n']}", va="center",
                    ha="left", color=INK2, fontsize=8)
            if st["n_ok"] == 0:
                for jj in (1, 2, 3):
                    axes[i, jj].text(0.02, yy, "no solution", transform=axes[i, jj].get_yaxis_transform(),
                                     va="center", ha="left", color=INK2, fontsize=8, style="italic")
                continue
            for jj, key in ((1, "t"), (3, "checks")):
                med, lo, hi = st[key]
                axes[i, jj].plot([lo, hi], [yy, yy], color=C1, lw=2, solid_capstyle="round", alpha=0.45)
                axes[i, jj].plot(med, yy, "o", ms=7, color=C1, mec="white", mew=1.5)
            raw, short = st["raw"][0], st["short"][0]
            axes[i, 2].plot([short, raw], [yy, yy], color=GRID, lw=2.5, zorder=1)
            axes[i, 2].plot(raw, yy, "o", ms=7, color=C1, mec="white", mew=1.5, zorder=3)
            axes[i, 2].plot(short, yy, "o", ms=7, color=C2, mec="white", mew=1.5, zorder=3)
        axes[i, 0].set_xlim(0, 125)
        axes[i, 0].set_xticks([0, 50, 100])
        axes[i, 0].set_xticklabels(["0%", "50%", "100%"])
        axes[i, 1].set_xscale("log")
        axes[i, 3].set_xscale("log")
    lengths = [st["raw"][0] for st in summary.values() if st["n_ok"]]
    axes[0, 2].set_xlim(0, max(lengths) * 1.06 if lengths else 1)   # shared by the column
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], marker="o", ls="", color=C1, ms=7, label="planner output (median)"),
               Line2D([], [], marker="o", ls="", color=C2, ms=7, label="after shortcutting (median)"),
               Line2D([], [], color=C1, lw=2, alpha=0.45, label="interquartile range")]
    fig.legend(handles=handles, loc="upper right", ncol=3, frameon=False, bbox_to_anchor=(0.99, 0.995))
    fig.text(0.01, 0.99, "Manipulator path planners in MuJoCo", fontsize=13, fontweight="bold",
             va="top", color=INK)
    fig.text(0.01, 0.955, meta, fontsize=9, va="top", color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(path, dpi=130, facecolor="white")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="xarm7")
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--planners", default=",".join(p for p in ORDER if p in PLANNERS))
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--refine-time", type=float, default=2.0,
                    help="RRT*/Informed RRT*: keep optimising this long after the first path")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--out", type=Path, default=ROOT / "results")
    ap.add_argument("--plot-only", action="store_true")
    args = ap.parse_args()
    args.scenes = args.scenes.split(",")
    args.planners = args.planners.split(",")

    rows = load_csv(args.out / "benchmark.csv") if args.plot_only else run_benchmark(args)
    if args.plot_only:
        args.scenes = [s for s in args.scenes if any(r["scene"] == s for r in rows)]
        args.planners = [p for p in args.planners if any(r["planner"] == p for r in rows)]
        args.trials = max(int(r["seed"]) for r in rows) + 1
    summary = summarise(rows)
    meta = (f"{args.robot}, {args.trials} seeds per cell, {args.time_limit:g} s limit"
            f" (RRT* variants refine {args.refine_time:g} s after their first path)")
    write_summary(summary, args.scenes, args.planners, args.out / "summary.md", meta)
    plot(summary, args.scenes, args.planners, args.out / "benchmark.png", meta)
    print((args.out / "summary.md").read_text())
    print(f"wrote {args.out / 'benchmark.csv'}, summary.md, benchmark.png")


if __name__ == "__main__":
    main()
