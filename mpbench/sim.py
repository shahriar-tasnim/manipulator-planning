"""Run a trajectory on the simulated arm (full MuJoCo dynamics).

The arm's own position servos (from the Menagerie model) track the
reference. The servo target gets a velocity feed-forward term so the
derivative gain does not make the arm lag behind the plan.
"""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .scenes import Scene
from .smoothing import Trajectory


@dataclass
class Execution:
    t: np.ndarray            # recorded times
    qpos: np.ndarray         # full qpos at each recorded time
    q_ref: np.ndarray        # reference joint positions
    max_tracking_error: float
    obstacle_contacts: int   # physics steps in which the arm touches an obstacle

    @property
    def q(self):
        return self.qpos


def joint_actuators(model, jids):
    act = []
    for j in jids:
        ids = [a for a in range(model.nu)
               if model.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and model.actuator_trnid[a, 0] == j]
        if not ids:
            raise ValueError(f"no actuator drives joint {model.joint(j).name}")
        act.append(ids[0])
    return np.array(act)


def execute(scene: Scene, traj: Trajectory, record_fps: float = 30.0, settle: float = 0.5) -> Execution:
    m, env = scene.model, scene.env
    d = mujoco.MjData(m)
    if m.nkey > 0:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qpos[env.qadr] = traj.q[0]
    d.qvel[:] = 0
    act = joint_actuators(m, env.jids)
    d.ctrl[act] = traj.q[0]
    mujoco.mj_forward(m, d)

    kp = m.actuator_gainprm[act, 0]
    kv = -m.actuator_biasprm[act, 2]
    ff = np.where(kp > 0, kv / np.maximum(kp, 1e-9), 0.0)   # velocity feed-forward
    robot = env.robot_geom
    obstacle = np.zeros(m.ngeom, bool)
    obstacle[env.obstacle_geoms] = True

    T = traj.duration + settle
    n_steps = int(np.ceil(T / m.opt.timestep))
    rec_every = max(1, int(round(1.0 / (record_fps * m.opt.timestep))))
    ts, qs, refs = [], [], []
    max_err, hits = 0.0, 0
    for k in range(n_steps + 1):
        t = k * m.opt.timestep
        q_ref, qd_ref = traj.sample(t)
        d.ctrl[act] = q_ref + ff * qd_ref
        if k % rec_every == 0:
            ts.append(t)
            qs.append(d.qpos.copy())
            refs.append(q_ref)
        max_err = max(max_err, float(np.max(np.abs(d.qpos[env.qadr] - q_ref))))
        for c in d.contact[: d.ncon]:
            if (robot[c.geom1] and obstacle[c.geom2]) or (robot[c.geom2] and obstacle[c.geom1]):
                hits += 1
                break
        mujoco.mj_step(m, d)
    return Execution(np.array(ts), np.array(qs), np.array(refs), max_err, hits)
