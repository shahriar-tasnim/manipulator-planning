"""STOMP: Stochastic Trajectory Optimization for Motion Planning
(Kalakrishnan et al. 2011).

A trajectory of N waypoints is improved by sampling smooth noisy copies of
it, scoring each waypoint with an obstacle-proximity cost, and moving each
waypoint towards the low-cost samples. It needs no gradients, only a cost.

Unlike the sampling planners it optimises *locally*: from a straight-line
start it can get stuck behind an obstacle. `restarts` re-seeds it through a
random collision-free via-point when it stops making progress.
(`seeded_stomp.py` instead starts it from an RRT-Connect path.)
"""
from __future__ import annotations

import numpy as np

from .base import Planner, PlanResult


class STOMP(Planner):
    """
    n_waypoints: interior waypoints
    n_rollouts: noisy samples per iteration
    noise: std of the exploration noise (rad)
    h: sensitivity of the exp(-h * normalised cost) weighting
    w_obstacle / w_smooth: cost weights
    min_iters: iterations before accepting a collision-free trajectory
    patience: iterations without improvement before a restart
    restarts: allow re-seeding through a random via-point
    """

    name = "stomp"
    defaults = dict(n_waypoints=40, n_rollouts=16, noise=0.25, h=10.0,
                    w_obstacle=100.0, w_smooth=0.05, min_iters=5, patience=25,
                    restarts=True, noise_decay=0.98)

    # ------------------------------------------- building blocks (shared)
    def _setup(self, N):
        """Smooth-noise factor L and update projection M for N interior waypoints."""
        # finite-difference acceleration matrix over [qs, theta, qg]
        A = np.zeros((N + 2, N + 2))
        for i in range(N + 2):
            A[i, i] = -2
            if i > 0:
                A[i, i - 1] = 1
            if i < N + 1:
                A[i, i + 1] = 1
        A = A[:, 1:-1]                              # boundary waypoints are fixed
        R_inv = np.linalg.inv(A.T @ A)
        self._N = N
        self._L = np.linalg.cholesky(R_inv)         # noise ~ N(0, R^-1): smooth noise
        self._M = R_inv / (R_inv.max(axis=0) * N)   # smoothing projection for updates

    def _state_costs(self, traj):
        return np.array([self.env.proximity_cost(q) for q in traj])

    def _total_cost(self, qs, theta, qg, sc=None):
        sc = self._state_costs(theta) if sc is None else sc
        acc = np.diff(np.vstack([qs, theta, qg]), 2, axis=0)
        return self.p["w_obstacle"] * sc.sum() + self.p["w_smooth"] * float(np.sum(acc * acc)) * self._N

    def _rollout_costs(self, rollouts, qs, qg):
        """(K, N) cost of every waypoint of every rollout: obstacle proximity only."""
        return np.array([self.p["w_obstacle"] * self._state_costs(r) for r in rollouts])

    def _update(self, theta, noise, qs, qg):
        """One iteration: K smooth noisy rollouts, a per-waypoint
        exp(-h * cost) weighted average of their noise, projected through M."""
        env, P = self.env, self.p
        K, (N, d) = P["n_rollouts"], theta.shape
        eps = np.einsum("ij,kjd->kid", self._L, self.rng.normal(size=(K, N, d))) * noise
        rollouts = np.clip(theta[None] + eps, env.lower, env.upper)
        S = self._rollout_costs(rollouts, qs, qg)
        smin, smax = S.min(0), S.max(0)
        expo = np.exp(-P["h"] * (S - smin) / np.maximum(smax - smin, 1e-10))
        Pw = expo / expo.sum(0)
        dtheta = np.einsum("kn,knd->nd", Pw, rollouts - theta[None])
        return np.clip(theta + self._M @ dtheta, env.lower, env.upper)

    # ------------------------------------------------------------ planner
    def _solve(self, qs, qg):
        env, rng, P = self.env, self.rng, self.p
        N = P["n_waypoints"]
        self._setup(N)

        def seed(via=None):
            if via is None:
                return np.linspace(qs, qg, N + 2)[1:-1]
            half = N // 2
            a = np.linspace(qs, via, half + 1)[1:]
            b = np.linspace(via, qg, N - half + 1)[:-1]
            return np.vstack([a, b])

        theta = seed()
        best_cost = self._total_cost(qs, theta, qg)
        noise = P["noise"]
        it = stall = restarts = 0
        while not self.timed_out():
            it += 1
            theta = self._update(theta, noise, qs, qg)
            noise *= P["noise_decay"]

            sc = self._state_costs(theta)
            cost = self._total_cost(qs, theta, qg, sc)
            if cost < best_cost - 1e-6:
                best_cost, stall = cost, 0
            else:
                stall += 1

            # no waypoint penetrates anything (cost < 1) -> exact check of every edge
            if it >= P["min_iters"] and sc.max() < 1.0:
                path = np.vstack([qs, theta, qg])
                if env.path_valid(path):
                    t = self.elapsed()
                    return PlanResult(True, path, t, t, 0, it,
                                      info=dict(iterations=it, restarts=restarts, cost=cost))
            if stall >= P["patience"] and P["restarts"]:
                via = env.sample(rng)
                while not env.is_valid(via) and not self.timed_out():
                    via = env.sample(rng)
                theta = seed(via)
                best_cost = self._total_cost(qs, theta, qg)
                noise, stall = P["noise"], 0
                restarts += 1
        return self.fail(it, iterations=it, restarts=restarts)
