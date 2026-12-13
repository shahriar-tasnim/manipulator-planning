"""Shared planner interface and a small array-backed tree."""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from ..env import PlanningEnv, path_length


@dataclass
class PlanResult:
    success: bool
    path: np.ndarray | None          # (N, dof) joint-space waypoints, start..goal
    time_to_first: float             # s until the first valid path (inf if none)
    total_time: float                # s spent in plan()
    n_checks: int                    # collision checks (incl. edge sub-steps)
    n_nodes: int                     # tree / roadmap size (or iterations for STOMP)
    cost_history: list = field(default_factory=list)  # [(t, path length)] for anytime planners
    info: dict = field(default_factory=dict)

    @property
    def length(self) -> float:
        return path_length(self.path) if self.path is not None else float("nan")


class Planner:
    """Base class. Subclasses implement _solve() and fill a PlanResult."""

    name = "base"
    defaults: dict = {}

    def __init__(self, env: PlanningEnv, **params):
        unknown = set(params) - set(self.defaults)
        if unknown:
            raise TypeError(f"{self.name}: unknown parameters {sorted(unknown)}; "
                            f"valid: {sorted(self.defaults)}")
        self.env = env
        self.p = {**self.defaults, **params}

    def plan(self, q_start, q_goal, time_limit: float = 10.0, seed: int | None = None) -> PlanResult:
        q_start = np.asarray(q_start, float)
        q_goal = np.asarray(q_goal, float)
        if not self.env.is_valid(q_start):
            raise ValueError("start configuration is in collision or out of limits")
        if not self.env.is_valid(q_goal):
            raise ValueError("goal configuration is in collision or out of limits")
        self.seed = seed
        self.rng = np.random.default_rng(seed)
        self.env.n_checks = 0
        self.t0 = time.perf_counter()
        self.deadline = self.t0 + time_limit
        res = self._solve(q_start, q_goal)
        res.total_time = time.perf_counter() - self.t0
        res.n_checks = self.env.n_checks
        return res

    # helpers
    def elapsed(self) -> float:
        return time.perf_counter() - self.t0

    def timed_out(self) -> bool:
        return time.perf_counter() > self.deadline

    def fail(self, n_nodes=0, **info) -> PlanResult:
        return PlanResult(False, None, float("inf"), 0.0, 0, n_nodes, info=info)

    def _solve(self, q_start, q_goal) -> PlanResult:  # pragma: no cover
        raise NotImplementedError


def steer(q_from, q_to, eta):
    d = q_to - q_from
    n = np.linalg.norm(d)
    if n <= eta:
        return q_to.copy(), True
    return q_from + d * (eta / n), False


class Tree:
    """Growable arrays of nodes, parents and cost-to-come."""

    def __init__(self, root, capacity: int = 2048):
        dof = len(root)
        self.nodes = np.empty((capacity, dof))
        self.parent = np.full(capacity, -1, dtype=np.int64)
        self.cost = np.zeros(capacity)
        self.n = 0
        self.add(root, -1, 0.0)

    def add(self, q, parent: int, cost: float = 0.0) -> int:
        if self.n == len(self.nodes):
            grow = len(self.nodes)
            self.nodes = np.vstack([self.nodes, np.empty_like(self.nodes)])
            self.parent = np.concatenate([self.parent, np.full(grow, -1, dtype=np.int64)])
            self.cost = np.concatenate([self.cost, np.zeros(grow)])
        i = self.n
        self.nodes[i] = q
        self.parent[i] = parent
        self.cost[i] = cost
        self.n += 1
        return i

    def sq_dists(self, q):
        diff = self.nodes[: self.n] - q
        return np.einsum("ij,ij->i", diff, diff)

    def nearest(self, q) -> int:
        return int(np.argmin(self.sq_dists(q)))

    def k_nearest(self, q, k: int):
        d = self.sq_dists(q)
        if k >= self.n:
            idx = np.argsort(d)
        else:
            idx = np.argpartition(d, k)[:k]
            idx = idx[np.argsort(d[idx])]
        return idx, np.sqrt(d[idx])

    def path_to(self, i: int) -> np.ndarray:
        out = []
        while i != -1:
            out.append(self.nodes[i])
            i = self.parent[i]
        return np.array(out[::-1])
