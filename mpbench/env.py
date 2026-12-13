"""Joint-space planning environment on top of a MuJoCo model.

MuJoCo does the heavy lifting: forward kinematics (mj_kinematics) and
narrow-phase collision detection (mj_collision). Everything the planners need
goes through this class, so a planner never touches MuJoCo directly.
"""
from __future__ import annotations

import copy
from collections import deque
from functools import lru_cache

import mujoco
import numpy as np

OBSTACLE_PREFIX = "obs_"


class PlanningEnv:
    def __init__(
        self,
        model: mujoco.MjModel,
        joint_names: list[str],
        ee_body: str,
        ee_offset=(0.0, 0.0, 0.0),
        approach_axis=(0.0, 0.0, 1.0),
        resolution: float = 0.025,
        padding: float = 0.01,
        safety_margin: float = 0.05,
        q_home=None,
        check_model: mujoco.MjModel | None = None,
    ):
        """
        resolution: max per-joint step (rad) when checking a straight edge.
        padding: obstacles count as hit within this distance (m). Edges are
            only checked at discrete steps and the real arm never tracks a
            plan perfectly, so without padding paths graze obstacles.
        check_model: the scene compiled with padded obstacles (optional).
        safety_margin: distance (m) at which obstacles start to cost something
            in the proximity cost used by optimisation planners (STOMP).
        """
        self.model = model
        self.data = mujoco.MjData(model)
        self.joint_names = list(joint_names)
        self.jids = np.array([model.joint(n).id for n in joint_names])
        self.qadr = model.jnt_qposadr[self.jids].copy()
        self.dadr = model.jnt_dofadr[self.jids].copy()
        self.dof = len(joint_names)

        rng = model.jnt_range[self.jids].copy()
        limited = model.jnt_limited[self.jids].astype(bool)
        # Joints with +-2pi (or no) limits are clamped to +-pi for planning:
        # it keeps the sampling space sane and avoids "wind-up" solutions.
        self.lower = np.where(limited, np.maximum(rng[:, 0], -np.pi), -np.pi)
        self.upper = np.where(limited, np.minimum(rng[:, 1], np.pi), np.pi)

        # Full qpos used for joints the planner does not control (e.g. gripper).
        self.qpos_default = model.key_qpos[0].copy() if model.nkey > 0 else model.qpos0.copy()
        self.data.qpos[:] = self.qpos_default

        self.ee_bid = model.body(ee_body).id
        self.ee_offset = np.asarray(ee_offset, dtype=float)
        self.approach_axis = np.asarray(approach_axis, dtype=float)
        self.q_home = np.asarray(q_home if q_home is not None else self.qpos_default[self.qadr], float)
        self.resolution = resolution
        self.safety_margin = safety_margin

        # Geoms that belong to the robot (any body below the world that moves)
        self.robot_geom = model.body_weldid[model.geom_bodyid] != 0
        self.obstacle_geoms = np.array(
            [i for i in range(model.ngeom)
             if (model.geom(i).name or "").startswith(OBSTACLE_PREFIX)], dtype=int)

        # Model used for collision checks. Ideally the same scene compiled with
        # obstacles grown by `padding` (see scenes.build_model); otherwise a
        # copy where environment geoms get a contact margin instead (note:
        # MuJoCo's box-box collider ignores margins).
        names = [model.geom(i).name or "" for i in range(model.ngeom)]
        static = (model.geom_bodyid == 0) | np.array([n.startswith(OBSTACLE_PREFIX) for n in names])
        self.padding = padding
        if check_model is None:
            check_model = copy.deepcopy(model)
            check_model.geom_margin[static] = padding
            check_model.geom_gap[static] = 0.0
        self._kmodel = check_model
        self._kdata = mujoco.MjData(self._kmodel)
        self._kdata.qpos[:] = self.qpos_default

        # Second model copy for the *proximity* query: obstacles (and floor)
        # get a contact margin, so MuJoCo also reports near-misses and their
        # signed distance. Robot-robot pairs keep margin 0. Only the floor (in
        # the world body) and the obs_ geoms count as environment (a robot base
        # that is welded to the world is not an obstacle).
        self._cmodel = copy.deepcopy(model)
        self._cmodel.geom_margin[static] = safety_margin
        self._cmodel.geom_gap[static] = 0.0
        self._cdata = mujoco.MjData(self._cmodel)
        self._cdata.qpos[:] = self.qpos_default

        self.n_checks = 0  # collision-check counter (reset per query by planners)

    # ------------------------------------------------------------------ basics
    def sample(self, rng: np.random.Generator) -> np.ndarray:
        return rng.uniform(self.lower, self.upper)

    @staticmethod
    def distance(a, b) -> float:
        return float(np.linalg.norm(np.asarray(a) - np.asarray(b)))

    def within_limits(self, q) -> bool:
        return bool(np.all(q >= self.lower - 1e-9) and np.all(q <= self.upper + 1e-9))

    def clip(self, q):
        return np.clip(q, self.lower, self.upper)

    def _set(self, q, data, model):
        data.qpos[self.qadr] = q
        mujoco.mj_kinematics(model, data)

    # --------------------------------------------------------------- collision
    def in_collision(self, q) -> bool:
        self.n_checks += 1
        self._set(q, self._kdata, self._kmodel)
        mujoco.mj_collision(self._kmodel, self._kdata)
        return self._kdata.ncon > 0

    def is_valid(self, q) -> bool:
        return self.within_limits(q) and not self.in_collision(q)

    def edge_valid(self, qa, qb, check_endpoint: bool = True) -> bool:
        """Straight joint-space segment qa->qb. Assumes qa is valid.

        Intermediate states are visited in bisection (van der Corput) order,
        which finds a collision in the middle of an edge much sooner than a
        linear sweep does.
        """
        qa = np.asarray(qa)
        qb = np.asarray(qb)
        if check_endpoint and not self.is_valid(qb):
            return False
        n = int(np.ceil(np.max(np.abs(qb - qa)) / self.resolution))
        if n <= 1:
            return True
        for k in _bisection_order(n):
            if self.in_collision(qa + (qb - qa) * (k / n)):
                return False
        return True

    def path_valid(self, path) -> bool:
        path = np.asarray(path)
        if not self.is_valid(path[0]):
            return False
        return all(self.edge_valid(path[i], path[i + 1]) for i in range(len(path) - 1))

    def contacts(self, q):
        """Human-readable list of contacts at q (handy for debugging scenes).
        Includes near-misses inside the padding (positive distance)."""
        m, d = self._kmodel, self._kdata
        self._set(q, d, m)
        mujoco.mj_collision(m, d)
        out = []
        for c in d.contact[: d.ncon]:
            n1 = m.geom(c.geom1).name or f"geom{c.geom1}"
            n2 = m.geom(c.geom2).name or f"geom{c.geom2}"
            b1 = m.body(m.geom_bodyid[c.geom1]).name
            b2 = m.body(m.geom_bodyid[c.geom2]).name
            out.append((f"{b1}/{n1}", f"{b2}/{n2}", float(c.dist)))
        return out

    # --------------------------------------------------------- proximity cost
    def proximity_cost(self, q) -> float:
        """Smooth-ish obstacle cost: sum over near/penetrating pairs of
        (margin - signed distance)^2, plus a large term for penetration."""
        self.n_checks += 1
        self._set(q, self._cdata, self._cmodel)
        mujoco.mj_collision(self._cmodel, self._cdata)
        cost = 0.0
        for c in self._cdata.contact[: self._cdata.ncon]:
            viol = c.includemargin - c.dist
            if viol > 0:
                cost += viol * viol
            if c.dist < 0:
                cost += 1.0 + 10.0 * (-c.dist)
        return cost

    def clearance(self, q) -> float:
        """Smallest robot-environment distance (capped at safety_margin)."""
        self._set(q, self._cdata, self._cmodel)
        mujoco.mj_collision(self._cmodel, self._cdata)
        if self._cdata.ncon == 0:
            return self.safety_margin
        return float(min(c.dist for c in self._cdata.contact[: self._cdata.ncon]))

    def obstacle_distance(self, q, distmax: float = 0.05) -> float:
        """Exact smallest distance (m) between the arm's collision geoms and the
        scene obstacles (unpadded, floor excluded), capped at distmax. Unlike
        clearance() it also sees box-box pairs, whose contact margins MuJoCo
        ignores (e.g. the xArm's finger pads against a shelf board)."""
        m, d = self.model, self.data
        if not hasattr(self, "_robot_cgeoms"):
            self._robot_cgeoms = [g for g in range(m.ngeom) if self.robot_geom[g]
                                  and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self._set(q, d, m)
        best = distmax
        for g1 in self._robot_cgeoms:
            for g2 in self.obstacle_geoms:
                best = min(best, mujoco.mj_geomDistance(m, d, g1, int(g2), distmax, None))
        return float(best)

    # ------------------------------------------------------------- kinematics
    def fk(self, q):
        """Tool-point position and ee rotation matrix at q."""
        self._set(q, self.data, self.model)
        R = self.data.xmat[self.ee_bid].reshape(3, 3).copy()
        p = self.data.xpos[self.ee_bid] + R @ self.ee_offset
        return p, R

    def ee_path(self, path, step: float = 0.02):
        """Tool-point positions along a joint-space path (densified)."""
        pts = []
        for q in densify(np.asarray(path), step):
            pts.append(self.fk(q)[0])
        return np.array(pts)

    def ik(self, target_pos, target_axis=None, rng=None, restarts: int = 60,
           iters: int = 300, require_valid: bool = True, n_solutions: int = 6):
        """Damped-least-squares IK for the tool point.

        target_axis: desired world direction of the tool's approach axis (e.g.
        [0,0,-1] = pointing down). Rotation about that axis is left free.
        Returns the valid solution closest to q_home, or None.
        """
        rng = rng or np.random.default_rng(0)
        target_pos = np.asarray(target_pos, float)
        if target_axis is not None:
            target_axis = np.asarray(target_axis, float)
            target_axis /= np.linalg.norm(target_axis)
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        sols = []
        for r in range(restarts):
            q = self.q_home.copy() if r == 0 else self.clip(
                self.q_home + rng.normal(0, 0.8 if r < restarts // 2 else 1.6, self.dof))
            for _ in range(iters):
                p, R = self.fk(q)
                e = target_pos - p
                errs = [e]
                mujoco.mj_comPos(self.model, self.data)  # mj_jac needs cdof
                mujoco.mj_jac(self.model, self.data, jacp, jacr, p, self.ee_bid)
                J = [jacp[:, self.dadr]]
                if target_axis is not None:
                    axis = R @ self.approach_axis
                    errs.append(np.cross(axis, target_axis))
                    J.append(jacr[:, self.dadr])
                err = np.concatenate(errs)
                if np.linalg.norm(e) < 1e-3 and (target_axis is None or np.linalg.norm(errs[1]) < 5e-3):
                    break
                Jm = np.vstack(J)
                lam = 0.05
                dq = Jm.T @ np.linalg.solve(Jm @ Jm.T + lam**2 * np.eye(len(err)), err)
                q = self.clip(q + np.clip(dq, -0.2, 0.2))
            p, R = self.fk(q)
            ok = np.linalg.norm(target_pos - p) < 2e-3
            if target_axis is not None:
                ok &= np.dot(R @ self.approach_axis, target_axis) > 0.999
            if ok and (not require_valid or self.is_valid(q)):
                sols.append(q.copy())
                if len(sols) >= n_solutions:
                    break
        if not sols:
            return None
        return min(sols, key=lambda s: np.linalg.norm(s - self.q_home))


@lru_cache(maxsize=4096)
def _bisection_order(n: int):
    """Indices 1..n-1 in coarse-to-fine order (midpoint first)."""
    order = []
    queue = deque([(0, n)])
    while queue:
        lo, hi = queue.popleft()
        if hi - lo < 2:
            continue
        mid = (lo + hi) // 2
        order.append(mid)
        queue.append((lo, mid))
        queue.append((mid, hi))
    return tuple(order)


def densify(path, step: float):
    """Insert intermediate waypoints so no joint moves more than `step` rad."""
    path = np.asarray(path, float)
    out = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.max(np.abs(b - a)) / step)))
        for k in range(1, n + 1):
            out.append(a + (b - a) * k / n)
    return np.array(out)


def path_length(path) -> float:
    path = np.asarray(path)
    if len(path) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
