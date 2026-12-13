#!/usr/bin/env python3
"""Plan one query, run it on the simulated arm and save a video.

Examples:
    python scripts/demo.py --scene shelf --planner rrt_connect --shortcut
    python scripts/demo.py --scene tabletop --planner informed_rrt_star --param refine_time=3
    python scripts/demo.py --scene tabletop --planner stomp --param n_rollouts=24
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mpbench  # noqa: E402,F401  (sets MUJOCO_GL before mujoco is imported)
import mujoco  # noqa: E402

from mpbench.pipeline import run  # noqa: E402
from mpbench.planners import PLANNERS  # noqa: E402
from mpbench.render import ExecutionPlayer, VideoWriter, make_camera, put_label  # noqa: E402
from mpbench.robots import ROBOTS  # noqa: E402
from mpbench.scenes import SCENES, load_scene  # noqa: E402


def parse_params(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        for cast in (int, float):
            try:
                v = cast(v)
                break
            except ValueError:
                pass
        else:
            v = {"true": True, "false": False, "none": None}.get(v.lower(), v)
        out[k] = v
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scene", default="shelf", choices=sorted(SCENES))
    ap.add_argument("--robot", default="xarm7", choices=sorted(ROBOTS))
    ap.add_argument("--planner", default="rrt_connect", choices=sorted(PLANNERS))
    ap.add_argument("--param", action="append", help="planner parameter, e.g. eta=0.5 (repeatable)")
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--shortcut", action="store_true", help="shortcut the path before executing")
    ap.add_argument("--video", default=None, help="output .mp4 (default results/demo_<scene>_<planner>.mp4)")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0, help="video playback speed")
    ap.add_argument("--size", default="960x540")
    args = ap.parse_args()

    scene = load_scene(args.scene, args.robot)
    params = parse_params(args.param)
    print(f"[{args.robot} / {args.scene}] {scene.plan.description}")
    print(f"planning with {args.planner} {params or ''} ...")
    out = run(scene, args.planner, seed=args.seed, time_limit=args.time_limit,
              do_shortcut=args.shortcut, params=params)
    for k, v in out.metrics.items():
        print(f"  {k:22s} {v:.4g}" if isinstance(v, float) else f"  {k:22s} {v}")
    if not out.result.success or args.no_video:
        return 0 if out.result.success else 1

    path = Path(args.video or Path(__file__).resolve().parent.parent / "results" /
                f"demo_{args.scene}_{args.planner}{'_shortcut' if args.shortcut else ''}.mp4")
    path.parent.mkdir(parents=True, exist_ok=True)
    W, H = map(int, args.size.split("x"))
    renderer = mujoco.Renderer(scene.model, H, W)
    player = ExecutionPlayer(scene, out.execution, renderer, make_camera(scene.plan.camera))
    m = out.metrics
    fps = 30
    step = args.speed  # recorded at 30 Hz
    label = [f"{args.planner}{' + shortcut' if args.shortcut else ''}  |  {args.scene}",
             f"planned in {m['time_to_first'] * 1000:.0f} ms, joint path {out.result.length:.2f} rad"
             + (f" -> {m['shortcut_length']:.2f} rad" if args.shortcut else ""),
             f"motion {m['duration']:.1f} s" + (f"  (x{args.speed:g})" if args.speed != 1 else "")]
    with VideoWriter(path, W, H, fps) as vw:
        i = 0.0
        while i < player.n_frames:
            vw.write(put_label(player.frame(int(i)), label))
            i += step
        last = player.frame(player.n_frames - 1)
        for _ in range(fps):
            vw.write(put_label(last.copy(), label))
    print(f"video: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
