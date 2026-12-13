#!/usr/bin/env python3
"""Cross-robot summary of results/<robot>/benchmark.csv and smoothing.csv.

Writes results/overview.md (tables) and results/overview.png (success heatmap).
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from mpbench.robots import ROBOTS as _CFG  # noqa: E402
from mpbench.stats import fmt_ci  # noqa: E402

# every robot in mpbench/robots.py that has results/<robot>/, in that order
ROBOTS = [(k, c.title) for k, c in _CFG.items()]
SCENES = [("tabletop", "Tabletop"), ("shelf", "Shelf"), ("window", "Window")]
PLANNERS = [("rrt", "RRT"), ("rrt_connect", "RRT-Connect"), ("rrt_star", "RRT*"), ("informed_rrt_star", "Informed RRT*"),
            ("prm", "PRM"), ("lazy_prm", "Lazy PRM"), ("stomp", "STOMP"), ("rrt_connect_stomp", "RRT-Connect + STOMP"),
            ("dijkstra", "Dijkstra"), ("astar", "A*"), ("weighted_astar", "Weighted A*")]
METHODS = [("raw", "raw RRT-Connect"), ("shortcut", "shortcut"), ("stomp", "STOMP"), ("shortcut+stomp", "shortcut + STOMP")]


def load(name):
    out = {}
    for r, _ in ROBOTS:
        f = ROOT / "results" / r / name
        if f.exists():
            out[r] = list(csv.DictReader(open(f)))
    return out


def med(xs):
    xs = [float(x) for x in xs if x not in ("", None)]
    return float(np.median(xs)) if xs else None


def ft(s):
    return "–" if s is None else f"{s * 1000:.0f} ms" if s < 1 else f"{s:.1f} s"


def main():
    bench, smooth = load("benchmark.csv"), load("smoothing.csv")
    robots = [(r, n) for r, n in ROBOTS if r in bench]
    cells = {}
    for r, _ in robots:
        for s, _ in SCENES:
            for p, _ in PLANNERS:
                rs = [x for x in bench[r] if x["scene"] == s and x["planner"] == p]
                ok = [x for x in rs if x["success"] == "True"]
                if rs:
                    cells[r, s, p] = dict(n=len(rs), ok=len(ok), t=med(x["time_to_first"] for x in ok),
                                          short=med(x["shortcut_length"] for x in ok))
    L = ["# Results overview\n",
         f"{len(robots)} robots × {len(SCENES)} scenes × {len(PLANNERS)} planners. 10 seeds per cell (grid planners run once: "
         "they have no randomness), 10 s limit, timings from a 2-core cloud machine. Per-robot detail: `results/<robot>/`.\n",
         "![success heatmap](overview.png)\n"]
    L.append(f"## All {len(robots)} arms together: solved, 95% interval, median time to the first path\n")
    L.append("Randomised planners: 10 seeds per arm. Grid planners: one run per arm, so their interval is over "
             "arms, not seeds. The Wilson interval assumes every run has the same chance of success; pooling "
             "arms with different chances makes it slightly wider than necessary, never narrower.\n")
    L += ["| planner | " + " | ".join(sn for _, sn in SCENES) + " |", "|---|" + "---|" * len(SCENES)]
    for p, pn in PLANNERS:
        row = []
        for s, _ in SCENES:
            cs = [cells[r, s, p] for r, _ in robots if (r, s, p) in cells]
            n, ok = sum(c["n"] for c in cs), sum(c["ok"] for c in cs)
            ts = [float(x["time_to_first"]) for r, _ in robots for x in bench[r]
                  if x["scene"] == s and x["planner"] == p and x["success"] == "True"]
            row.append(f"{ok}/{n} ({fmt_ci(ok, n)})" + (f" · {ft(float(np.median(ts)))}" if ts else "") if n else "–")
        L.append(f"| {pn} | " + " | ".join(row) + " |")
    L.append("")
    L.append("## Solved and median time to the first path, per arm\n")
    for s, sn in SCENES:
        L += [f"### {sn}\n", "| planner | " + " | ".join(n for _, n in robots) + " |", "|---|" + "---:|" * len(robots)]
        for p, pn in PLANNERS:
            row = []
            for r, _ in robots:
                c = cells.get((r, s, p))
                row.append("" if not c else f"{c['ok']}/{c['n']}" + (f" · {ft(c['t'])}" if c["ok"] else ""))
            L.append(f"| {pn} | " + " | ".join(row) + " |")
        L.append("")
    L.append("## Median joint path length after shortcutting (rad)\n")
    for s, sn in SCENES:
        L += [f"### {sn}\n", "| planner | " + " | ".join(n for _, n in robots) + " |", "|---|" + "---:|" * len(robots)]
        for p, pn in PLANNERS:
            row = [(f"{c['short']:.2f}" if (c := cells.get((r, s, p))) and c["short"] is not None else "–") for r, _ in robots]
            L.append(f"| {pn} | " + " | ".join(row) + " |")
        L.append("")
    if smooth:
        L.append("## Post-processing: joint path length / motion time, median of 10 seeds\n")
        L.append("Every method starts from the same RRT-Connect path; motion time uses the same limits (1 rad/s, 2 rad/s²).\n")
        for s, sn in SCENES:
            L += [f"### {sn}\n", "| robot | " + " | ".join(m for _, m in METHODS) + " |", "|---|" + "---:|" * len(METHODS)]
            for r, rn in robots:
                if r not in smooth:
                    continue
                row = []
                for k, _ in METHODS:
                    rs = [x for x in smooth[r] if x["scene"] == s and x["method"] == k and x["success"] == "True"]
                    row.append("–" if not rs else f"{med(x['length'] for x in rs):.2f} rad / {med(x['motion_time'] for x in rs):.1f} s")
                L.append(f"| {rn} | " + " | ".join(row) + " |")
            L.append("")
    (ROOT / "results" / "overview.md").write_text("\n".join(L) + "\n")
    heatmap(cells, robots, ROOT / "results" / "overview.png")
    print("wrote results/overview.md, overview.png")


def heatmap(cells, robots, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap

    INK, INK2 = "#191919", "#666666"
    cmap = LinearSegmentedColormap.from_list("cobalt", ["#eef2ff", "#9db1f5", "#1240e0", "#0a2584"])
    plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.edgecolor": "none"})
    fig, axes = plt.subplots(1, 3, figsize=(max(15, 3 * (1.9 + 0.62 * len(robots))), 6.2), sharey=True)
    for ax, (s, sn) in zip(axes, SCENES):
        M = np.full((len(PLANNERS), len(robots)), np.nan)
        for i, (p, _) in enumerate(PLANNERS):
            for j, (r, _) in enumerate(robots):
                c = cells.get((r, s, p))
                if c:
                    M[i, j] = c["ok"] / c["n"]
        ax.imshow(M, cmap=cmap, vmin=0, vmax=1, aspect="auto")
        for i, (p, _) in enumerate(PLANNERS):
            for j, (r, _) in enumerate(robots):
                c = cells.get((r, s, p))
                if c:
                    ax.text(j, i, f"{c['ok']}/{c['n']}", ha="center", va="center", fontsize=9.5,
                            color="white" if c["ok"] / c["n"] > 0.5 else INK)
        ax.set_xticks(range(len(robots)), [n for _, n in robots], color=INK2)
        ax.set_yticks(range(len(PLANNERS)), [n for _, n in PLANNERS], color=INK)
        ax.set_xticks(np.arange(-0.5, len(robots)), minor=True)
        ax.set_yticks(np.arange(-0.5, len(PLANNERS)), minor=True)
        ax.grid(which="minor", color="white", linewidth=2)
        ax.tick_params(which="both", length=0)
        ax.set_title(sn, fontsize=13, fontweight="bold", loc="left", pad=10)
    fig.suptitle("Solved out of 10 seeds (grid planners: out of 1), 10 s limit", x=0.01, ha="left", fontsize=12, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=130, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
