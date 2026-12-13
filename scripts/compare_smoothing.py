#!/usr/bin/env python3
"""Shortcutting vs STOMP as post-processing for RRT-Connect paths.

For every scene and seed, RRT-Connect plans once and the *same* path is
post-processed four ways:

  raw             RRT-Connect's own path, untouched
  shortcut        random shortcutting (what the pipeline does)
  stomp           seeded STOMP from the raw path        (planner rrt_connect_stomp)
  shortcut+stomp  shortcutting, then STOMP on the result (rrt_connect_stomp, shortcut_first)

Each result is time-parameterised (same velocity/acceleration limits) and
executed on the simulated arm. Writes results/smoothing.csv and
results/smoothing.md.

Examples:
    python scripts/compare_smoothing.py
    python scripts/compare_smoothing.py --scenes shelf --trials 20 --robot panda
    python scripts/compare_smoothing.py --param w_length=0     # pure STOMP cost
"""
import argparse
import csv
import sys
import time
from multiprocessing import Pool
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mpbench  # noqa: E402,F401
import numpy as np  # noqa: E402

from mpbench.scenes import SCENES  # noqa: E402

METHODS = ["raw", "shortcut", "stomp", "shortcut+stomp"]
FIELDS = ["scene", "robot", "seed", "method", "success", "length", "ee_length", "motion_time",
          "min_distance", "post_time", "waypoints", "stomp_improved", "sim_contacts", "tracking_error"]
_scenes = {}


def _parse(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = {"true": True, "false": False}.get(v.lower(), None)
        if out[k] is None:
            out[k] = float(v) if any(c in v for c in ".e") else int(v)
    return out


def _job(args):
    scene_name, robot, seed, time_limit, params = args
    from mpbench.env import path_length
    from mpbench.pipeline import _ee_length
    from mpbench.planners import make_planner
    from mpbench.scenes import load_scene
    from mpbench.sim import execute
    from mpbench.smoothing import shortcut, time_parameterize

    key = (scene_name, robot)
    if key not in _scenes:
        _scenes[key] = load_scene(scene_name, robot)
    scene = _scenes[key]
    env, qs, qg = scene.env, scene.q_start, scene.q_goal
    base = dict(scene=scene_name, robot=robot, seed=seed)

    rc = make_planner("rrt_connect", env).plan(qs, qg, time_limit=time_limit, seed=seed)
    if not rc.success:
        return [dict(base, method=m, success=False) for m in METHODS]

    def measure(method, path, post_time, improved=""):
        traj = time_parameterize(path, env)
        ex = execute(scene, traj)
        dist = min(env.obstacle_distance(q) for q in traj.q[::5])     # every 50 ms
        return dict(base, method=method, success=True, length=path_length(path),
                    ee_length=_ee_length(env, path), motion_time=traj.duration,
                    min_distance=dist, post_time=post_time, waypoints=len(path),
                    stomp_improved=improved, sim_contacts=ex.obstacle_contacts,
                    tracking_error=ex.max_tracking_error)

    rows = [measure("raw", rc.path, 0.0)]
    t = time.perf_counter()
    short = shortcut(rc.path, env, rng=np.random.default_rng(seed))
    rows.append(measure("shortcut", short, time.perf_counter() - t))
    for method, extra in (("stomp", {}), ("shortcut+stomp", {"shortcut_first": True})):
        r = make_planner("rrt_connect_stomp", env, **params, **extra).plan(
            qs, qg, time_limit=time_limit, seed=seed)
        assert abs(r.cost_history[0][1] - rc.length) < 1e-9, "RRT-Connect stage differs"
        rows.append(measure(method, r.path, r.total_time - r.time_to_first, r.info["improved"]))
    return rows


def _med(rows, field):
    v = np.array([float(r[field]) for r in rows], float)
    return float(np.median(v)) if len(v) else float("nan")


def write_summary(rows, scenes, path, meta):
    lines = [f"# Shortcutting vs STOMP\n\n{meta}\n",
             "Medians over seeds. Every method starts from the same RRT-Connect path. "
             "`motion` is the time-parameterised duration (1 rad/s, 2 rad/s² limits), "
             "`closest` the smallest arm-obstacle distance along it (capped at 5 cm), "
             "`post-processing` the time spent after RRT-Connect.\n"]
    for s in scenes:
        rs = [r for r in rows if r["scene"] == s and r["success"]]
        if not rs:
            continue
        n = len({r["seed"] for r in rows if r["scene"] == s})
        lines += [f"\n## {s}\n",
                  "| method | joint length | tool path | motion | closest | post-processing | STOMP improved | sim contacts |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|"]
        for m in METHODS:
            mr = [r for r in rs if r["method"] == m]
            if not mr:
                continue
            pt = _med(mr, "post_time")
            pts = "–" if m == "raw" else (f"{pt * 1000:.0f} ms" if pt < 1 else f"{pt:.2f} s")
            imp = (f"{sum(r['stomp_improved'] in (True, 'True') for r in mr)}/{len(mr)}"
                   if "stomp" in m else "–")
            lines.append(f"| {m} | {_med(mr, 'length'):.2f} rad | {_med(mr, 'ee_length'):.2f} m | "
                         f"{_med(mr, 'motion_time'):.1f} s | {_med(mr, 'min_distance') * 100:.1f} cm | "
                         f"{pts} | {imp} | {sum(int(r['sim_contacts']) > 0 for r in mr)}/{len(mr)} runs |")
        ok = len({r["seed"] for r in rs})
        if ok < n:
            lines.append(f"\nRRT-Connect found no path for {n - ok} of {n} seeds.")
    Path(path).write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="xarm7")
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--time-limit", type=float, default=30.0,
                    help="per planning call; generous so STOMP stops on its own criteria")
    ap.add_argument("--param", action="append", help="rrt_connect_stomp parameter, e.g. w_length=0")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--out", type=Path, default=ROOT / "results")
    args = ap.parse_args()
    scenes = args.scenes.split(",")
    params = _parse(args.param)

    jobs = [(s, args.robot, seed, args.time_limit, params) for s in scenes for seed in range(args.trials)]
    print(f"{len(jobs)} queries x {len(METHODS)} methods on {args.jobs} worker(s) ...", flush=True)
    rows, t0 = [], time.time()
    with Pool(args.jobs) as pool:
        for i, rs in enumerate(pool.imap_unordered(_job, jobs), 1):
            rows += rs
            r = {x["method"]: x for x in rs}
            msg = "no path" if not rs[0]["success"] else "  ".join(
                f"{m} {r[m]['length']:.1f} rad/{r[m]['motion_time']:.1f} s" for m in METHODS)
            print(f"[{i:3d}/{len(jobs)}] {rs[0]['scene']:9s} seed {rs[0]['seed']:2d}  {msg}  "
                  f"({time.time() - t0:.0f}s elapsed)", flush=True)
    rows.sort(key=lambda r: (scenes.index(r["scene"]), r["seed"], METHODS.index(r["method"])))
    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / "smoothing.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows({k: r.get(k, "") for k in FIELDS} for r in rows)
    meta = f"{args.robot}, {args.trials} seeds per scene" + (f", STOMP parameters {params}" if params else "")
    write_summary(rows, scenes, args.out / "smoothing.md", meta)
    print((args.out / "smoothing.md").read_text())
    print(f"wrote {args.out / 'smoothing.csv'}, smoothing.md")


if __name__ == "__main__":
    main()
