#!/usr/bin/env python3
"""Export robots, scenes and simulated runs for the 3D viewer (docs/index.html).

  docs/data/robots/<robot>.json        kinematic tree + decimated visual meshes
  docs/data/scenes.json                obstacles, descriptions, cameras
  docs/data/runs/<robot>_<scene>.json  every planner's seed-0 plan, executed in
                                       MuJoCo three ways (raw / shortcut /
                                       shortcut + STOMP): arm joint angles at
                                       30 fps from the physics simulation
  docs/data/results.json               benchmark + smoothing medians per cell

The viewer only replays these recordings; nothing is simulated in the browser.

    python scripts/export_web.py                      # everything (~15 min on 2 cores)
    python scripts/export_web.py --robots xarm7 --scenes tabletop
"""
import argparse
import base64
import csv
import json
import sys
import time
from multiprocessing import Pool
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mpbench  # noqa: E402,F401
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from mpbench.robots import ROBOTS  # noqa: E402
from mpbench.scenes import SCENES, ScenePlan  # noqa: E402

ORDER = ["rrt", "rrt_connect", "rrt_star", "informed_rrt_star", "prm", "lazy_prm", "stomp",
         "rrt_connect_stomp", "dijkstra", "astar", "weighted_astar"]
VARIANTS = ["raw", "shortcut", "stomp"]
OUT = ROOT / "docs" / "data"
FACE_BUDGET = 40000          # triangles per robot after decimation


def r4(a, d=4):
    return np.round(np.asarray(a, float), d).tolist()


def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


# ------------------------------------------------------------------ robots ---
def export_robot(robot):
    import fast_simplification
    from mpbench.scenes import load_scene
    sc = load_scene("tabletop", robot)
    m, env = sc.model, sc.env
    d = mujoco.MjData(m)
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    skip = {0, m.body("obstacles").id}
    bodies = [b for b in range(m.nbody) if b not in skip]
    idx = {b: i for i, b in enumerate(bodies)}
    used = sorted({int(m.geom_dataid[g]) for b in bodies for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b])
                   if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[g] <= 2})
    total = sum(int(m.mesh_facenum[i]) for i in used) or 1
    meshes, mid = [], {}
    for i in used:
        v0, nv, f0, nf = m.mesh_vertadr[i], m.mesh_vertnum[i], m.mesh_faceadr[i], m.mesh_facenum[i]
        V, F = m.mesh_vert[v0:v0 + nv].astype(np.float32), m.mesh_face[f0:f0 + nf].astype(np.int32)
        # weld duplicate vertices (OBJ/STL files often store each triangle's
        # corners separately), otherwise the decimator has no edges to collapse
        V, inv = np.unique(np.round(V, 5), axis=0, return_inverse=True)
        F = inv.reshape(-1)[F]
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        nf = len(F)
        target = max(150, int(nf * min(1.0, FACE_BUDGET / total)))
        if nf > target:
            V, F = fast_simplification.simplify(V, F, target_reduction=1 - target / nf)
        mid[i] = len(meshes)
        meshes.append(dict(v=b64(V.astype(np.float32)), f=b64(F.astype(np.uint16 if len(V) < 65536 else np.uint32)),
                           wide=len(V) >= 65536))
    out = []
    for b in bodies:
        joints = [dict(type=int(m.jnt_type[j]), axis=r4(m.jnt_axis[j]), pos=r4(m.jnt_pos[j]), qadr=int(m.jnt_qposadr[j]))
                  for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b])]
        geoms = []
        for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
            if m.geom_group[g] > 2 or m.geom_rgba[g][3] == 0 and m.geom_matid[g] < 0:
                continue
            mat = m.geom_matid[g]
            rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
            e = dict(type=int(m.geom_type[g]), size=r4(m.geom_size[g]), pos=r4(m.geom_pos[g]), quat=r4(m.geom_quat[g]),
                     rgba=r4(rgba, 3), shine=round(float(m.mat_shininess[mat]), 2) if mat >= 0 else 0.5)
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                e["mesh"] = mid[int(m.geom_dataid[g])]
            geoms.append(e)
        out.append(dict(name=m.body(b).name, parent=idx.get(int(m.body_parentid[b]), -1),
                        pos=r4(m.body_pos[b]), quat=r4(m.body_quat[b]), joints=joints, geoms=geoms))
    cfg = ROBOTS[robot]
    data = dict(name=robot, dof=len(env.qadr), arm_qadr=[int(a) for a in env.qadr], qpos0=r4(d.qpos),
                ee=dict(body=idx[env.ee_bid], offset=r4(cfg.ee_offset)), bodies=out, meshes=meshes,
                faces=int(sum(m.mesh_facenum[i] for i in used)))
    path = OUT / "robots" / f"{robot}.json"
    path.write_text(json.dumps(data, separators=(",", ":")))
    return robot, path.stat().st_size


def write_robot_index():
    """docs/data/robots/index.json: every exported robot, in robots.py order,
    so the viewer picks up a new arm without code changes."""
    have = {p.stem for p in (OUT / "robots").glob("*.json") if p.stem != "index"}
    order = [r for r in ROBOTS if r in have] + sorted(have - set(ROBOTS))
    idx = [dict(name=r, label=ROBOTS[r].title if r in ROBOTS else r) for r in order]
    (OUT / "robots" / "index.json").write_text(json.dumps(idx))


# ------------------------------------------------------------------- scenes ---
def export_scenes():
    out = {}
    for name, fn in SCENES.items():
        p = ScenePlan()
        fn(p)
        out[name] = dict(description=p.description, camera=p.camera, start=r4(p.start[0]), goal=r4(p.goal[0]),
                         obstacles=[dict(kind=k, name=n, pos=r4(pos), size=r4(size), rgba=r4(rgba, 3))
                                    for k, n, pos, size, rgba in p.obstacles])
    (OUT / "scenes.json").write_text(json.dumps(out, separators=(",", ":")))


# --------------------------------------------------------------------- runs ---
def _variant(scene, path, t_post):
    from mpbench.env import path_length
    from mpbench.pipeline import _ee_length
    from mpbench.sim import execute
    from mpbench.smoothing import time_parameterize
    env = scene.env
    traj = time_parameterize(path, env)
    ex = execute(scene, traj, record_fps=30.0)
    dist = min(env.obstacle_distance(q) for q in traj.q[::5])
    return dict(length=round(path_length(path), 3), tool_length=round(_ee_length(env, path), 3),
                motion=round(traj.duration, 2), waypoints=len(path), post_time=round(t_post, 3),
                tracking_error=round(ex.max_tracking_error, 4), contacts=int(ex.obstacle_contacts),
                closest=round(dist, 4), q=r4(ex.qpos[:, env.qadr]))


def export_runs(args):
    robot, scene_name, time_limit, planners = args
    from mpbench.pipeline import run
    from mpbench.planners.seeded_stomp import stomp_smooth
    from mpbench.scenes import load_scene
    from mpbench.smoothing import shortcut
    sc = load_scene(scene_name, robot)
    env = sc.env
    runs = {}
    for p in planners:
        params = {"refine_time": 2.0} if "rrt_star" in p else {}
        o = run(sc, p, seed=0, time_limit=time_limit, do_shortcut=False, do_execute=False, params=params)
        m = o.metrics
        rec = dict(success=bool(m["success"]), time=round(m["time_to_first"], 4) if m["success"] else None,
                   total_time=round(m["total_time"], 3), checks=int(m["collision_checks"]), nodes=int(m["nodes"] or 0))
        if m["success"]:
            raw = o.result.path
            t = time.perf_counter()
            short = shortcut(raw, env, rng=np.random.default_rng(0))
            t_short = time.perf_counter() - t
            smooth, info = stomp_smooth(env, short, seed=0)
            rec["variants"] = {"raw": _variant(sc, raw, 0.0), "shortcut": _variant(sc, short, t_short),
                               "stomp": _variant(sc, smooth, t_short + info["time"])}
            rec["variants"]["stomp"]["improved"] = bool(info["improved"])
        runs[p] = rec
    data = dict(robot=robot, scene=scene_name, fps=30, time_limit=time_limit, seed=0,
                q_start=r4(sc.q_start), q_goal=r4(sc.q_goal), planners=runs)
    path = OUT / "runs" / f"{robot}_{scene_name}.json"
    path.write_text(json.dumps(data, separators=(",", ":")))
    ok = sum(r["success"] for r in runs.values())
    return f"{robot}/{scene_name}: {ok}/{len(runs)} planners found a path ({path.stat().st_size // 1024} KB)"


# ------------------------------------------------------------------ results ---
def _med(xs):
    xs = [float(x) for x in xs if x not in ("", None)]
    return round(float(np.median(xs)), 4) if xs else None


def export_results(robots):
    out = {}
    for r in robots:
        f = ROOT / "results" / r / "benchmark.csv"
        if not f.exists():
            continue
        rows = list(csv.DictReader(open(f)))
        cell = {}
        for s in SCENES:
            for p in ORDER:
                rs = [x for x in rows if x["scene"] == s and x["planner"] == p]
                ok = [x for x in rs if x["success"] == "True"]
                if rs:
                    cell[f"{s}/{p}"] = dict(n=len(rs), ok=len(ok), time=_med(x["time_to_first"] for x in ok),
                                            raw=_med(x["raw_length"] for x in ok), short=_med(x["shortcut_length"] for x in ok),
                                            checks=_med(x["collision_checks"] for x in ok))
        sm = ROOT / "results" / r / "smoothing.csv"
        smooth = {}
        if sm.exists():
            srows = list(csv.DictReader(open(sm)))
            for s in SCENES:
                for meth in ("raw", "shortcut", "stomp", "shortcut+stomp"):
                    rs = [x for x in srows if x["scene"] == s and x["method"] == meth and x["success"] == "True"]
                    if rs:
                        smooth[f"{s}/{meth}"] = dict(length=_med(x["length"] for x in rs), motion=_med(x["motion_time"] for x in rs),
                                                     closest=_med(x["min_distance"] for x in rs), post=_med(x["post_time"] for x in rs))
        out[r] = dict(benchmark=cell, smoothing=smooth)
    (OUT / "results.json").write_text(json.dumps(out, separators=(",", ":")))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", default=",".join(ROBOTS))
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--time-limit", type=float, default=10.0)
    ap.add_argument("--planners", default=",".join(ORDER))
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--only", choices=["robots", "runs", "results"], help="export just one part")
    args = ap.parse_args()
    robots, scenes = args.robots.split(","), args.scenes.split(",")
    for sub in ("robots", "runs"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)
    export_scenes()
    if args.only in (None, "robots"):
        for r in robots:
            name, size = export_robot(r)
            print(f"robot {name}: {size // 1024} KB", flush=True)
    if args.only in (None, "runs"):
        jobs = [(r, s, args.time_limit, args.planners.split(",")) for r in robots for s in scenes]
        with Pool(args.jobs) as pool:
            for msg in pool.imap_unordered(export_runs, jobs):
                print(msg, flush=True)
    write_robot_index()
    if args.only in (None, "results"):
        # every robot with a benchmark, not only --robots, so adding one arm keeps the others
        export_results([r for r in ROBOTS if (ROOT / "results" / r / "benchmark.csv").exists()])
        print("results.json written")


if __name__ == "__main__":
    main()
