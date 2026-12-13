"""RRT* (Karaman & Frazzoli 2011) and Informed RRT* (Gammell et al. 2014).

Both are *anytime*: they return the first solution's timing but keep
improving the path until the time limit (or `refine_time` after the first
solution) runs out.
"""
from __future__ import annotations

import math

import numpy as np

from .base import Planner, PlanResult, Tree, steer


class RRTStar(Planner):
    """k-nearest RRT*.

    eta: max extension per step (rad)
    goal_bias: probability of sampling the goal
    k_factor: neighbours k = k_factor * e * (1 + 1/d) * log(n)
    refine_time: keep optimising this long after the first solution
        (None = until the time limit)
    informed: once a path of cost c exists, sample only from the ellipsoid
        of states that could possibly improve it (Informed RRT*)
    """

    name = "rrt_star"
    defaults = dict(eta=1.0, goal_bias=0.05, k_factor=1.0, refine_time=None, informed=False)

    def _solve(self, qs, qg):
        env, eta, rng = self.env, self.p["eta"], self.rng
        d = env.dof
        T = Tree(qs)
        children: list[set] = [set()]
        k_rrt = self.p["k_factor"] * math.e * (1.0 + 1.0 / d)

        goal_links: dict[int, float] = {}       # node -> distance to goal (edge verified)
        best_cost, best_node = math.inf, -1
        t_first = math.inf
        history = []
        it = 0

        # informed-sampling frame
        c_min = np.linalg.norm(qg - qs)
        centre = (qs + qg) / 2
        C = _rotation_to_world((qg - qs) / c_min)

        stop_at = self.deadline
        while not self.timed_out() and self.elapsed() < stop_at - self.t0:
            it += 1
            if self.p["informed"] and best_cost < math.inf:
                q_rand = _sample_ellipsoid(rng, centre, C, best_cost, c_min, env)
            elif rng.random() < self.p["goal_bias"]:
                q_rand = qg
            else:
                q_rand = env.sample(rng)

            i_near = T.nearest(q_rand)
            q_new, _ = steer(T.nodes[i_near], q_rand, eta)
            if not env.is_valid(q_new):
                continue

            k = min(T.n, int(math.ceil(k_rrt * math.log(T.n + 1))) + 1)
            nbrs, dists = T.k_nearest(q_new, k)
            # choose parent: cheapest cost-to-come first, check edges lazily
            via = T.cost[nbrs] + dists
            order = np.argsort(via)
            parent = -1
            for o in order:
                if env.edge_valid(T.nodes[nbrs[o]], q_new, check_endpoint=False):
                    parent, c_new = int(nbrs[o]), float(via[o])
                    break
            if parent < 0:
                continue
            j = T.add(q_new, parent, c_new)
            children.append(set())
            children[parent].add(j)

            # rewire neighbours through the new node if that is cheaper
            for nb, dist in zip(nbrs, dists):
                nb = int(nb)
                if nb == parent:
                    continue
                new_c = c_new + dist
                if new_c + 1e-9 < T.cost[nb] and env.edge_valid(q_new, T.nodes[nb], check_endpoint=False):
                    children[T.parent[nb]].discard(nb)
                    T.parent[nb] = j
                    children[j].add(nb)
                    _propagate(T, children, nb, new_c - T.cost[nb])

            # try to reach the goal
            dg = float(np.linalg.norm(q_new - qg))
            if dg <= eta and env.edge_valid(q_new, qg, check_endpoint=False):
                goal_links[j] = dg

            if goal_links:
                cand = min(goal_links, key=lambda n: T.cost[n] + goal_links[n])
                c = T.cost[cand] + goal_links[cand]
                if c < best_cost - 1e-9:
                    best_cost, best_node = c, cand
                    if t_first == math.inf:
                        t_first = self.elapsed()
                        if self.p["refine_time"] is not None:
                            stop_at = min(self.deadline, self.t0 + t_first + self.p["refine_time"])
                    history.append((self.elapsed(), best_cost))

        if best_node < 0:
            return self.fail(T.n, iterations=it)
        path = np.vstack([T.path_to(best_node), qg[None]])
        return PlanResult(True, path, t_first, 0.0, 0, T.n, cost_history=history,
                          info=dict(iterations=it, first_cost=history[0][1]))


class InformedRRTStar(RRTStar):
    name = "informed_rrt_star"
    defaults = dict(RRTStar.defaults, informed=True)


def _propagate(T: Tree, children, root: int, delta: float):
    stack = [root]
    while stack:
        n = stack.pop()
        T.cost[n] += delta
        stack.extend(children[n])


def _rotation_to_world(a1):
    """Rotation whose first column is a1 (unit vector), via SVD."""
    d = len(a1)
    M = np.outer(a1, np.eye(d)[0])
    U, _, Vt = np.linalg.svd(M)
    D = np.eye(d)
    D[-1, -1] = np.linalg.det(U) * np.linalg.det(Vt.T)
    return U @ D @ Vt


def _sample_ellipsoid(rng, centre, C, c_best, c_min, env, tries=100):
    d = len(centre)
    r1 = c_best / 2.0
    ri = math.sqrt(max(c_best**2 - c_min**2, 0.0)) / 2.0
    L = np.diag([r1] + [ri] * (d - 1))
    for _ in range(tries):
        x = rng.normal(size=d)
        x *= rng.random() ** (1.0 / d) / np.linalg.norm(x)   # uniform in unit ball
        q = C @ (L @ x) + centre
        if env.within_limits(q):
            return q
    return env.sample(rng)
