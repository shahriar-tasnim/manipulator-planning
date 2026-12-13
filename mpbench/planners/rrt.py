"""RRT and RRT-Connect (LaValle 1998; Kuffner & LaValle 2000)."""
from __future__ import annotations

import numpy as np

from .base import Planner, PlanResult, Tree, steer


class RRT(Planner):
    """Single tree from the start, biased towards the goal.

    eta: max extension per step (rad, joint-space L2)
    goal_bias: probability of sampling the goal itself
    """

    name = "rrt"
    defaults = dict(eta=1.0, goal_bias=0.1)

    def _solve(self, qs, qg):
        env, eta = self.env, self.p["eta"]
        T = Tree(qs)
        it = 0
        while not self.timed_out():
            it += 1
            q_rand = qg if self.rng.random() < self.p["goal_bias"] else env.sample(self.rng)
            i = T.nearest(q_rand)
            q_new, _ = steer(T.nodes[i], q_rand, eta)
            if not env.edge_valid(T.nodes[i], q_new):
                continue
            j = T.add(q_new, i)
            if np.linalg.norm(q_new - qg) <= eta and env.edge_valid(q_new, qg, check_endpoint=False):
                g = T.add(qg, j)
                path = T.path_to(g)
                t = self.elapsed()
                return PlanResult(True, path, t, t, 0, T.n, info=dict(iterations=it))
        return self.fail(T.n, iterations=it)


TRAPPED, ADVANCED, REACHED = 0, 1, 2


class RRTConnect(Planner):
    """Two trees (start and goal) that take turns extending towards a random
    sample and then greedily *connecting* towards each other."""

    name = "rrt_connect"
    defaults = dict(eta=1.0)

    def _extend(self, T: Tree, q):
        i = T.nearest(q)
        q_new, reached = steer(T.nodes[i], q, self.p["eta"])
        if not self.env.edge_valid(T.nodes[i], q_new):
            return TRAPPED, -1
        j = T.add(q_new, i)
        return (REACHED if reached else ADVANCED), j

    def _connect(self, T: Tree, q):
        while True:
            status, j = self._extend(T, q)
            if status != ADVANCED:
                return status, j

    def _solve(self, qs, qg):
        Ta, Tb = Tree(qs), Tree(qg)
        a_is_start = True
        it = 0
        while not self.timed_out():
            it += 1
            q_rand = self.env.sample(self.rng)
            status, ia = self._extend(Ta, q_rand)
            if status != TRAPPED:
                status_b, ib = self._connect(Tb, Ta.nodes[ia])
                if status_b == REACHED:
                    pa, pb = Ta.path_to(ia), Tb.path_to(ib)
                    path = np.vstack([pa, pb[::-1][1:]])  # drop duplicated meeting point
                    if not a_is_start:
                        path = path[::-1]
                    t = self.elapsed()
                    return PlanResult(True, path, t, t, 0, Ta.n + Tb.n, info=dict(iterations=it))
            Ta, Tb = Tb, Ta
            a_is_start = not a_is_start
        return self.fail(Ta.n + Tb.n, iterations=it)
