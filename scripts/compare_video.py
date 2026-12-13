#!/usr/bin/env python3
"""Side-by-side video: every planner solving the same query, each executed on
the simulated arm. Shows each planner's *raw* output (no shortcutting) so the
character of each algorithm is visible; pass --shortcut to compare the
post-processed paths instead.

Example:
    python scripts/compare_video.py --scene window
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mpbench  # noqa: E402,F401
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from mpbench.pipeline import run  # noqa: E402
from mpbench.render import ExecutionPlayer, VideoWriter, make_camera, put_label, still  # noqa: E402
from mpbench.scenes import SCENES, load_scene  # noqa: E402

ORDER = ["rrt", "rrt_connect", "rrt_star", "informed_rrt_star", "prm", "lazy_prm", "stomp",
         "rrt_connect_stomp", "dijkstra", "astar", "weighted_astar"]


def info_tile(h, w, scene, args, speed=1.0):
    img = np.full((h, w, 3), 24, np.uint8)
    import textwrap
    lines = [f"scene: {scene.name}", *textwrap.wrap(scene.plan.description, 44), "",
             f"robot: {scene.robot.name}, seed {args.seed}",
             f"time limit {args.time_limit:g} s per planner",
             "raw planner output" if not args.shortcut else "after shortcutting",
             "", "yellow = tool path, green = start, red = goal"]
    if speed > 1.05:
        lines.append(f"playback x{speed:.1f}")
    import cv2
    y = 28
    for i, t in enumerate(lines):
        cv2.putText(img, t, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55 if i else 0.65,
                    (235, 235, 235), 1, cv2.LINE_AA)
        y += 25
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scene", default="window", choices=sorted(SCENES))
    ap.add_argument("--robot", default="xarm7")
    ap.add_argument("--planners", default=",".join(ORDER))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--refine-time", type=float, default=2.0)
    ap.add_argument("--shortcut", action="store_true")
    ap.add_argument("--max-seconds", type=float, default=16.0,
                    help="speed the video up so it lasts at most this long")
    ap.add_argument("--tile", default="480x270")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    scene = load_scene(args.scene, args.robot)
    planners = args.planners.split(",")
    outs = {}
    for p in planners:
        params = {"refine_time": args.refine_time} if "rrt_star" in p else {}
        o = run(scene, p, seed=args.seed, time_limit=args.time_limit,
                do_shortcut=args.shortcut, params=params)
        outs[p] = o
        m = o.metrics
        if o.result.success:
            print(f"{p:18s} ok  {m['time_to_first']:.3f}s  raw {m['raw_length']:.2f} rad  "
                  f"shortcut {m['shortcut_length']:.2f} rad  motion {m['duration']:.1f}s  "
                  f"sim contacts {m['sim_obstacle_contacts']}", flush=True)
        else:
            print(f"{p:18s} no path in {args.time_limit:g}s", flush=True)

    W, H = map(int, args.tile.split("x"))
    renderer = mujoco.Renderer(scene.model, H, W)
    cam = make_camera(scene.plan.camera)
    players, labels = {}, {}
    for p, o in outs.items():
        m = o.metrics
        if o.result.success:
            players[p] = ExecutionPlayer(scene, o.execution, renderer, cam)
            length = m["shortcut_length"] if args.shortcut else m["raw_length"]
            t = m["time_to_first"]
            labels[p] = [p, f"found in {t * 1000:.0f} ms" if t < 1 else f"found in {t:.2f} s",
                         f"{length:.1f} rad, {m['duration']:.0f} s motion"]
            if "stomp_time" in o.result.info:      # rrt_connect_stomp: show the refinement cost too
                labels[p][1] += f" + {o.result.info['stomp_time']:.1f} s STOMP"
        else:
            labels[p] = [p, f"no path in {args.time_limit:g} s"]
    fallback = still(scene, scene.q_start, renderer, cam)
    fallback = (fallback * 0.45).astype(np.uint8)

    n_frames = max((pl.n_frames for pl in players.values()), default=1)
    speed = max(1.0, n_frames / 30.0 / args.max_seconds)    # recorded at 30 Hz
    out_frames = int(np.ceil(n_frames / speed * args.fps / 30.0))
    tiles_n = len(planners) + 1
    cols = min((4, 3), key=lambda c: -tiles_n % c)   # fewest empty tiles, 4 on a tie
    rows = int(np.ceil(tiles_n / cols))
    path = Path(args.out or ROOT / "results" / f"compare_{args.scene}{'_shortcut' if args.shortcut else ''}.mp4")
    path.parent.mkdir(parents=True, exist_ok=True)
    info = info_tile(H, W, scene, args, speed)
    print(f"rendering {out_frames} frames ({rows}x{cols} grid, playback x{speed:.1f}) ...", flush=True)
    with VideoWriter(path, W * cols, H * rows, args.fps) as vw:
        for f in range(out_frames + args.fps):          # +1 s hold at the end
            src = min(int(f * speed * 30.0 / args.fps), n_frames - 1)
            tiles = []
            for p in planners:
                img = players[p].frame(src) if p in players else fallback.copy()
                tiles.append(put_label(img, labels[p]))
            tiles.append(info)
            while len(tiles) < rows * cols:
                tiles.append(np.zeros_like(info))
            grid = np.vstack([np.hstack(tiles[r * cols:(r + 1) * cols]) for r in range(rows)])
            grid[:, W - 1::W] = 0   # thin separators
            grid[H - 1::H, :] = 0
            vw.write(grid)
    print(f"video: {path}")


if __name__ == "__main__":
    main()
