"""A* and Dijkstra on a grid in joint space.

The configuration space is cut into a lattice with spacing `resolution`
(rad), anchored at the start. From each lattice point the search can step
one cell along any single joint, forwards or backwards, so a 7-joint arm has
14 neighbours per point. Every step costs `resolution`.

These are the textbook graph searches; only the heuristic differs:

  dijkstra        expands points in order of cost from the start (h = 0)
  astar           adds h = L1 distance to the goal, which is exact in free
                  space for single-joint steps; finds the shortest grid path
  weighted_astar  f = g + 3h: greedier, much faster, paths up to 3x longer

The lattice is never built: points are created as the search reaches them.
Points are collision-checked when generated; the short edge into a point is
checked only when it is expanded (lazily), as in Lazy PRM. The search stops
at a point within one cell of the goal that has a free straight edge to it.

The lesson is about dimension. A 2-joint arm has about a thousand grid
points at 0.2 rad; a 7-joint arm has ~3 x 10^10. Dijkstra cannot cover
enough of them, and A* only gets through when its heuristic leads it past
the obstacles quickly. There is no randomness: every run gives the same
path, and the planner is complete only down to the grid resolution.
"""
from __future__ import annotations

import heapq
import itertools

import numpy as np

from .base import Planner, PlanResult


class GridAStar(Planner):
    """
    resolution: lattice spacing (rad), also the cost of one step
    weight: f = g + weight * h. 1 = A* (optimal on the lattice),
        >1 = weighted A* (greedier, finds a path sooner, up to weight x longer),
        0 = Dijkstra
    """

    name = "astar"
    deterministic = True            # the benchmark runs it once, not once per seed
    defaults = dict(resolution=0.2, weight=1.0)

    def _solve(self, qs, qg):
        env, P = self.env, self.p
        res, w = float(P["resolution"]), float(P["weight"])
        d = len(qs)
        steps = [(j, s) for j in range(d) for s in (1, -1)]
        tie = itertools.count()

        def q_of(k):
            return qs + res * np.asarray(k, float)

        def h(q):
            return float(np.abs(q - qg).sum())

        valid = {}                      # lattice point -> collision-free?

        def point_ok(k):
            if k not in valid:
                valid[k] = env.is_valid(q_of(k))
            return valid[k]

        start = (0,) * d
        g = {start: 0.0}                # best known cost (not yet verified)
        parent, closed, bad = {}, set(), set()
        h0 = h(qs)
        # entries: (f, tie-break, counter, g, point, parent); Dijkstra breaks
        # ties first-in-first-out, A* prefers the point closer to the goal
        open_ = [(w * h0, h0 if w else 0.0, next(tie), 0.0, start, None)]

        while open_ and not self.timed_out():
            _, _, _, gk, k, pk = heapq.heappop(open_)
            if k in closed or gk > g.get(k, np.inf):
                continue                # stale entry
            q = q_of(k)
            if pk is not None and not env.edge_valid(q_of(pk), q, check_endpoint=False):
                bad.add((pk, k))
                # offer k again from its other expanded neighbours
                g.pop(k, None)
                for j, s in steps:
                    nb = k[:j] + (k[j] + s,) + k[j + 1:]
                    if nb in closed and (nb, k) not in bad and g[nb] + res < g.get(k, np.inf):
                        g[k] = g[nb] + res
                        hk = h(q)
                        heapq.heappush(open_, (g[k] + w * hk, hk if w else 0.0, next(tie), g[k], k, nb))
                continue
            closed.add(k)
            parent[k] = pk

            if np.max(np.abs(q - qg)) <= res + 1e-9 and env.edge_valid(q, qg):
                path = [qg]
                while k is not None:
                    path.append(q_of(k))
                    k = parent[k]
                path = _merge_straight(np.array(path[::-1]))
                t = self.elapsed()
                return PlanResult(True, path, t, t, 0, len(closed),
                                  info=dict(expanded=len(closed), generated=len(valid)))

            for j, s in steps:
                nk = k[:j] + (k[j] + s,) + k[j + 1:]
                if nk in closed:
                    continue
                gn = gk + res
                if gn >= g.get(nk, np.inf) or not point_ok(nk):
                    continue
                g[nk] = gn
                hn = h(q_of(nk))
                heapq.heappush(open_, (gn + w * hn, hn if w else 0.0, next(tie), gn, nk, k))
        return self.fail(len(closed), expanded=len(closed), generated=len(valid))


class GridDijkstra(GridAStar):
    """Dijkstra = A* without the heuristic (weight 0)."""

    name = "dijkstra"
    defaults = dict(GridAStar.defaults, weight=0.0)


class GridWeightedAStar(GridAStar):
    """Weighted A*: trusts the heuristic 3x, trading path length for speed."""

    name = "weighted_astar"
    defaults = dict(GridAStar.defaults, weight=3.0)


def _merge_straight(path):
    """Drop points in the middle of straight runs (same joint, same direction)."""
    keep = [0]
    for i in range(1, len(path) - 1):
        if not np.allclose(path[i] - path[i - 1], path[i + 1] - path[i]):
            keep.append(i)
    keep.append(len(path) - 1)
    return path[keep]
