"""Seeded STOMP: RRT-Connect finds a path, STOMP optimises it.

Plain STOMP starts from a straight line and gets stuck behind obstacles on
the shelf and the window. Here RRT-Connect does the global search and STOMP
only refines its path, which makes it an alternative to random
shortcutting as a post-processing step.

With the same seed, the RRT-Connect stage returns exactly the path that the
`rrt_connect` planner returns, so the two can be compared run by run.
"""
from __future__ import annotations

import time

import numpy as np

from ..env import path_length
from ..smoothing import shortcut
from .base import PlanResult
from .rrt import RRTConnect
from .stomp import STOMP


def resample(path, n):
    """About n points along the polyline, evenly spaced, keeping every vertex,
    so the result is the same (collision-free) path with more waypoints."""
    path = np.asarray(path, float)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    k = np.maximum(1, np.round(seg / max(seg.sum(), 1e-12) * (n - 1)).astype(int))
    pts = [path[0]]
    for a, b, m in zip(path[:-1], path[1:], k):
        pts += [a + (b - a) * j / m for j in range(1, m + 1)]
    return np.array(pts)


class SeededSTOMP(STOMP):
    """
    eta: RRT-Connect step size (rad)
    spacing: target joint-space distance between STOMP waypoints (rad); the
        waypoint count follows from the path length, within
        [min_waypoints, max_waypoints]
    iters: max STOMP iterations; it stops earlier after `patience`
        iterations without lowering the cost
    noise: largest standard deviation of the exploration noise (rad). Unlike
        plain STOMP, the noise is normalised so this does not grow with the
        number of waypoints: a refiner needs small, local perturbations.
    w_length: weight of a squared-velocity (path length) term, as in CHOMP.
        STOMP's own acceleration cost removes kinks but hardly notices a long
        smooth detour; this term pulls the path straight. Set 0 for pure STOMP.
    shortcut_first: shortcut the RRT-Connect path (as the pipeline does, same
        seed) before STOMP, so STOMP only smooths what shortcutting leaves
    others: as in STOMP
    Rollouts are scored by obstacle proximity *plus* each waypoint's
    acceleration (as ROS's STOMP does), so the update also straightens and
    evens out the path where it is already clear of obstacles.
    The result is the lowest-cost trajectory that passed a full collision
    check; if STOMP never beat its starting path, that path is returned
    unchanged (with its original waypoints).
    """

    name = "rrt_connect_stomp"
    defaults = dict(eta=1.0, spacing=0.2, min_waypoints=20, max_waypoints=120,
                    iters=150, patience=20, n_rollouts=16, noise=0.1, noise_decay=0.98,
                    h=10.0, w_obstacle=100.0, w_smooth=0.05, w_length=0.05, shortcut_first=False)

    def _rollout_costs(self, rollouts, qs, qg):
        S = super()._rollout_costs(rollouts, qs, qg)
        K = len(rollouts)
        full = np.concatenate([np.broadcast_to(qs, (K, 1, len(qs))), rollouts,
                               np.broadcast_to(qg, (K, 1, len(qg)))], axis=1)
        acc = np.diff(full, 2, axis=1)                   # (K, N, dof), one per interior waypoint
        S = S + self.p["w_smooth"] * self._N * np.einsum("knd,knd->kn", acc, acc)
        if self.p["w_length"]:
            v2 = np.einsum("knd,knd->kn", *(np.diff(full, axis=1),) * 2)   # (K, N+1) segments
            S = S + self.p["w_length"] * self._N * 0.5 * (v2[:, :-1] + v2[:, 1:])
        return S

    def _total_cost(self, qs, theta, qg, sc=None):
        cost = super()._total_cost(qs, theta, qg, sc)
        if self.p["w_length"]:
            v = np.diff(np.vstack([qs, theta, qg]), axis=0)
            cost += self.p["w_length"] * self._N * float(np.sum(v * v))
        return cost

    def _solve(self, qs, qg):
        env, P = self.env, self.p
        rrt = RRTConnect(env, eta=P["eta"])
        rrt.rng, rrt.t0, rrt.deadline = self.rng, self.t0, self.deadline
        first = rrt._solve(qs, qg)
        if not first.success:
            return first
        t_first, seed_path = first.time_to_first, first.path
        if P["shortcut_first"]:
            seed_path = shortcut(seed_path, env, rng=np.random.default_rng(self.seed))
        best_path, it, n_wp = self._refine(qs, qg, seed_path)

        t = self.elapsed()
        hist = [(t_first, first.length), (t, path_length(best_path))]   # RRT-Connect, final
        return PlanResult(True, best_path, t_first, t, 0, first.n_nodes, cost_history=hist,
                          info=dict(iterations=it, waypoints=n_wp,
                                    improved=best_path is not seed_path, stomp_time=t - t_first))

    def _refine(self, qs, qg, seed_path):
        """STOMP from seed_path; returns (best collision-free path, iterations, waypoints)."""
        env, P = self.env, self.p
        n = np.clip(np.ceil(path_length(seed_path) / P["spacing"]) + 1,
                    P["min_waypoints"] + 2, P["max_waypoints"] + 2)
        full = resample(seed_path, int(n))
        theta = full[1:-1]
        self._setup(len(theta))
        self._L /= np.sqrt((self._L ** 2).sum(1)).max()   # noise std <= P["noise"] everywhere

        cost = self._total_cost(qs, theta, qg)
        best_path, best_cost = seed_path, cost    # STOMP must beat this to replace it
        lowest, noise = cost, P["noise"]
        it = stall = 0
        while it < P["iters"] and stall < P["patience"] and not self.timed_out():
            it += 1
            theta = self._update(theta, noise, qs, qg)
            noise *= P["noise_decay"]
            sc = self._state_costs(theta)
            cost = self._total_cost(qs, theta, qg, sc)
            if cost < lowest - 1e-6:
                lowest, stall = cost, 0
            else:
                stall += 1
            # waypoints clear of obstacles and cheaper than the best so far
            # -> exact check of every edge (as in plain STOMP)
            if cost < best_cost and sc.max() < 1.0:
                cand = np.vstack([qs, theta, qg])
                if env.path_valid(cand):
                    best_path, best_cost = cand, cost

        return best_path, it, len(theta)


def stomp_smooth(env, path, seed: int = 0, time_limit: float = 30.0, **params):
    """Seeded-STOMP refinement of any collision-free path (e.g. a shortcut one).
    Returns (path, info); the path is returned unchanged if STOMP can't improve it."""
    pl = SeededSTOMP(env, **params)
    pl.seed, pl.rng = seed, np.random.default_rng(seed)
    pl.t0 = time.perf_counter()
    pl.deadline = pl.t0 + time_limit
    path = np.asarray(path, float)
    best, it, n_wp = pl._refine(path[0], path[-1], path)
    return best, dict(iterations=it, waypoints=n_wp, improved=best is not path, time=pl.elapsed())
