"""Post-processing: shortcutting and time parameterisation."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from .env import PlanningEnv, densify


# ------------------------------------------------------------ shortcutting
def shortcut(path, env: PlanningEnv, iters: int = 300, rng=None) -> np.ndarray:
    """Random partial shortcutting: pick two points anywhere along the path
    (not just at vertices) and splice in a straight segment if it is free."""
    rng = rng or np.random.default_rng(0)
    path = np.asarray(path, float).copy()
    for _ in range(iters):
        if len(path) < 3:
            break
        seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        s1, s2 = np.sort(rng.uniform(0, cum[-1], 2))
        i1 = min(np.searchsorted(cum, s1, "right") - 1, len(seg) - 1)
        i2 = min(np.searchsorted(cum, s2, "right") - 1, len(seg) - 1)
        if i1 == i2:
            continue
        q1 = path[i1] + (path[i1 + 1] - path[i1]) * (s1 - cum[i1]) / max(seg[i1], 1e-12)
        q2 = path[i2] + (path[i2 + 1] - path[i2]) * (s2 - cum[i2]) / max(seg[i2], 1e-12)
        # check all three new edges: path[i1]->q1, q1->q2, q2->path[i2+1]
        # (the outer two lie on old edges, but are re-sampled at new points)
        if (env.edge_valid(q1, q2)
                and env.edge_valid(path[i1], q1)
                and env.edge_valid(q2, path[i2 + 1], check_endpoint=False)):
            path = np.vstack([path[: i1 + 1], q1, q2, path[i2 + 1:]])
            path = _dedupe(path)
    return _prune(path, env)


def _dedupe(path, tol=1e-6):
    keep = [0] + [i for i in range(1, len(path)) if np.linalg.norm(path[i] - path[i - 1]) > tol]
    return path[keep]


def _prune(path, env):
    """Greedily drop vertices whose neighbours can see each other."""
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not env.edge_valid(path[i], path[j], check_endpoint=False):
            j -= 1
        out.append(path[j])
        i = j
    return np.array(out)


# ------------------------------------------------------ time parameterising
@dataclass
class Trajectory:
    t: np.ndarray       # (T,)
    q: np.ndarray       # (T, dof)
    qd: np.ndarray
    qdd: np.ndarray

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def sample(self, t: float):
        """Linear interpolation of (q, qd) at time t (clamped)."""
        t = min(max(t, 0.0), self.t[-1])
        i = min(np.searchsorted(self.t, t, "right") - 1, len(self.t) - 2)
        a = (t - self.t[i]) / max(self.t[i + 1] - self.t[i], 1e-12)
        return (self.q[i] + a * (self.q[i + 1] - self.q[i]),
                self.qd[i] + a * (self.qd[i + 1] - self.qd[i]))


def time_parameterize(path, env: PlanningEnv | None = None, vmax=1.0, amax=2.0,
                      dt=0.01, max_seg=0.25) -> Trajectory:
    """Cubic spline through the waypoints with per-segment time scaling.

    Segment durations start from the joint-velocity limit and are stretched
    where the spline would exceed vmax or amax, so sharp corners slow down
    locally instead of slowing the whole motion. If an env is given, the
    sampled trajectory is collision-checked; on failure the waypoints are
    densified (which pins the spline closer to the polyline) and it retries;
    as a last resort it stops at every waypoint (exactly follows the path).
    """
    for step in (max_seg, max_seg / 2, max_seg / 4):
        wp = _dedupe(densify(np.asarray(path, float), step))
        if len(wp) < 2:
            wp = np.vstack([wp, wp])
        dq = np.max(np.abs(np.diff(wp, axis=0)), axis=1)
        dur = np.maximum(dq / vmax * 1.5, 1e-3)
        dur[0] = max(dur[0], np.sqrt(2 * dq[0] / amax) * 2)      # room to accelerate
        dur[-1] = max(dur[-1], np.sqrt(2 * dq[-1] / amax) * 2)   # ... and to stop
        for _ in range(60):
            t = np.concatenate([[0.0], np.cumsum(dur)])
            cs = CubicSpline(t, wp, bc_type="clamped")
            ratio = np.zeros(len(dur))
            for i in range(len(dur)):
                ts = np.linspace(t[i], t[i + 1], 8)
                v = np.abs(cs(ts, 1)).max() / vmax
                a = np.sqrt(np.abs(cs(ts, 2)).max() / amax)
                ratio[i] = max(v, a)
            if ratio.max() <= 1.01:
                break
            stretch = np.clip(ratio, 1.0, 1.5)
            # also relax neighbours: spline segments are coupled
            stretch = np.maximum(stretch, np.r_[1.0, stretch[:-1] ** 0.5])
            stretch = np.maximum(stretch, np.r_[stretch[1:] ** 0.5, 1.0])
            dur *= stretch
        ts = np.arange(0.0, t[-1] + dt / 2, dt)
        traj = Trajectory(ts, cs(ts), cs(ts, 1), cs(ts, 2))
        if env is None or env.path_valid(traj.q[:: max(1, int(0.05 / dt))].tolist() + [traj.q[-1]]):
            return traj
    return stop_and_go(path, vmax, amax, dt)


def stop_and_go(path, vmax=1.0, amax=2.0, dt=0.01) -> Trajectory:
    """Trapezoidal velocity profile on each straight segment, stopping at
    every waypoint. Follows the planned polyline exactly."""
    path = _dedupe(np.asarray(path, float))
    ts, qs, qds, qdds = [], [], [], []
    t0 = 0.0
    for a, b in zip(path[:-1], path[1:]):
        D = float(np.max(np.abs(b - a)))           # limiting joint travel
        u = (b - a) / D                            # direction scaled so |u|_inf = 1
        ta = vmax / amax
        if D < vmax * ta:                          # triangular profile
            ta = np.sqrt(D / amax)
            tc, vp = 0.0, amax * ta
        else:
            tc, vp = (D - vmax * ta) / vmax, vmax
        T = 2 * ta + tc
        for t in np.arange(0.0, T, dt):
            if t < ta:
                s, sd, sdd = 0.5 * amax * t * t, amax * t, amax
            elif t < ta + tc:
                s, sd, sdd = 0.5 * amax * ta * ta + vp * (t - ta), vp, 0.0
            else:
                r = T - t
                s, sd, sdd = D - 0.5 * amax * r * r, amax * r, -amax
            ts.append(t0 + t)
            qs.append(a + u * s)
            qds.append(u * sd)
            qdds.append(u * sdd)
        t0 += T
    ts.append(t0)
    qs.append(path[-1])
    qds.append(np.zeros_like(path[-1]))
    qdds.append(np.zeros_like(path[-1]))
    return Trajectory(np.array(ts), np.array(qs), np.array(qds), np.array(qdds))
