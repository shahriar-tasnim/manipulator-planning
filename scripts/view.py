#!/usr/bin/env python3
"""Interactive MuJoCo viewer: plan, then loop the motion in a window.

Needs a display (run it on your own machine, not a headless server).
On macOS use `mjpython scripts/view.py ...` instead of `python`.

    python scripts/view.py --scene shelf --planner rrt_connect --shortcut
    python scripts/view.py --scene window --planner rrt_connect_stomp --param shortcut_first=true

Keys in the viewer: Space pauses MuJoCo's own sim; close the window to quit.
"""
import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("MUJOCO_GL", "glfw")

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402
import numpy as np  # noqa: E402

from mpbench.pipeline import run  # noqa: E402
from mpbench.planners import PLANNERS  # noqa: E402
from mpbench.render import draw_overlay  # noqa: E402
from mpbench.scenes import SCENES, load_scene  # noqa: E402


def parse_params(items):
    """--param key=value (repeatable) -> dict, with numbers and true/false parsed."""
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
    ap.add_argument("--robot", default="xarm7")
    ap.add_argument("--planner", default="rrt_connect", choices=sorted(PLANNERS))
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--shortcut", action="store_true")
    ap.add_argument("--param", action="append", help="planner parameter, e.g. eta=0.5 (repeatable)")
    args = ap.parse_args()

    scene = load_scene(args.scene, args.robot)
    out = run(scene, args.planner, seed=args.seed, time_limit=args.time_limit,
              do_shortcut=args.shortcut, do_execute=True, params=parse_params(args.param))
    print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in out.metrics.items()})
    if not out.result.success:
        print("no path found")
        return

    ex, env, m = out.execution, scene.env, scene.model
    trail = np.array([env.fk(q[env.qadr])[0] for q in ex.qpos])
    start, goal = env.fk(scene.q_start)[0], env.fk(scene.q_goal)[0]
    d = mujoco.MjData(m)
    with mujoco.viewer.launch_passive(m, d) as v:
        cam = scene.plan.camera
        v.cam.lookat[:] = cam["lookat"]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = cam["distance"], cam["azimuth"], cam["elevation"]
        while v.is_running():
            t0 = time.time()
            for i, qpos in enumerate(ex.qpos):
                if not v.is_running():
                    break
                d.qpos[:] = qpos
                mujoco.mj_forward(m, d)
                with v.lock():
                    v.user_scn.ngeom = 0
                    draw_overlay(v.user_scn, trail, start, goal, upto=i + 1)
                v.sync()
                time.sleep(max(0.0, ex.t[i] - (time.time() - t0)))
            time.sleep(1.0)


if __name__ == "__main__":
    main()
