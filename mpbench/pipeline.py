"""plan -> (shortcut) -> time-parameterise -> execute, with metrics."""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from .env import path_length
from .planners import PlanResult, make_planner
from .scenes import Scene
from .sim import Execution, execute
from .smoothing import Trajectory, shortcut, time_parameterize


@dataclass
class RunOutput:
    planner: str
    result: PlanResult
    path: np.ndarray | None          # path that was executed (raw or shortcut)
    traj: Trajectory | None
    execution: Execution | None
    metrics: dict


def run(scene: Scene, planner: str, seed: int = 0, time_limit: float = 10.0,
        do_shortcut: bool = False, do_execute: bool = True, params: dict | None = None,
        vmax: float = 1.0, amax: float = 2.0) -> RunOutput:
    env = scene.env
    pl = make_planner(planner, env, **(params or {}))
    res = pl.plan(scene.q_start, scene.q_goal, time_limit=time_limit, seed=seed)
    m = dict(scene=scene.name, robot=scene.robot.name, planner=planner, seed=seed,
             success=res.success, time_to_first=res.time_to_first, total_time=res.total_time,
             collision_checks=res.n_checks, nodes=res.n_nodes)
    if not res.success:
        return RunOutput(planner, res, None, None, None, m)

    m["raw_length"] = res.length
    m["raw_waypoints"] = len(res.path)
    m["raw_ee_length"] = _ee_length(env, res.path)
    m["raw_min_clearance"] = min(env.clearance(q) for q in _dense(res.path))
    if res.cost_history:
        m["first_length"] = res.cost_history[0][1]

    t = time.perf_counter()
    short = shortcut(res.path, env, rng=np.random.default_rng(seed))
    m["shortcut_time"] = time.perf_counter() - t
    m["shortcut_length"] = path_length(short)
    m["shortcut_ee_length"] = _ee_length(env, short)

    path = short if do_shortcut else res.path
    traj = time_parameterize(path, env, vmax=vmax, amax=amax)
    m["duration"] = traj.duration
    ex = None
    if do_execute:
        ex = execute(scene, traj)
        m["tracking_error"] = ex.max_tracking_error
        m["sim_obstacle_contacts"] = ex.obstacle_contacts
    return RunOutput(planner, res, path, traj, ex, m)


def _dense(path, step=0.05):
    from .env import densify
    return densify(path, step)


def _ee_length(env, path) -> float:
    pts = env.ee_path(path)
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
