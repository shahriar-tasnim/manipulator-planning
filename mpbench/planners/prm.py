"""PRM (Kavraki et al. 1996) and Lazy PRM (Bohlin & Kavraki 2000).

The roadmap grows in batches until start and goal are connected. Lazy PRM
skips edge checks while building; it searches the graph first and only
collision-checks the edges on the candidate path, deleting the bad ones and
searching again.

PRM is a *multi-query* method: the roadmap can be reused for many start/goal
pairs in the same scene. Here every query starts from scratch so the
comparison with the single-query planners is fair; call plan() with
reuse_roadmap=True to keep the roadmap between queries.
"""
from __future__ import annotations

import heapq

import numpy as np

from .base import Planner, PlanResult

UNKNOWN, VALID = 0, 1


class PRM(Planner):
    """
    batch: valid samples added per round
    k: neighbours each new node connects to
    max_edge: don't try edges longer than this (rad)
    lazy: Lazy PRM edge evaluation
    reuse_roadmap: keep the roadmap across plan() calls
    """

    name = "prm"
    defaults = dict(batch=300, k=10, max_edge=1.5, lazy=False, reuse_roadmap=False)

    def __init__(self, env, **params):
        super().__init__(env, **params)
        self._reset()

    def _reset(self):
        self._buf = np.empty((1024, self.env.dof))
        self._n = 0
        self.adj: list[dict[int, list]] = []   # adj[i][j] = [weight, status]

    @property
    def nodes(self):
        return self._buf[: self._n]

    def _add_node(self, q) -> int:
        if self._n == len(self._buf):
            self._buf = np.vstack([self._buf, np.empty_like(self._buf)])
        i = self._n
        self._buf[i] = q
        self._n += 1
        self.adj.append({})
        n = i
        if n == 0:
            return i
        diff = self.nodes[:-1] - q
        d = np.sqrt(np.einsum("ij,ij->i", diff, diff))
        k = min(self.p["k"], n)
        cand = np.argpartition(d, k - 1)[:k] if k < n else np.arange(n)
        for j in cand:
            j = int(j)
            w = float(d[j])
            if w > self.p["max_edge"] or j in self.adj[i]:
                continue
            if self.p["lazy"]:
                status = UNKNOWN
            elif self.env.edge_valid(self.nodes[j], q, check_endpoint=False):
                status = VALID
            else:
                continue
            edge = [w, status]
            self.adj[i][j] = edge
            self.adj[j][i] = edge
        return i

    def _astar(self, s, g):
        goal_q = self.nodes[g]
        h = lambda n: float(np.linalg.norm(self.nodes[n] - goal_q))  # noqa: E731
        g_cost = {s: 0.0}
        parent = {s: -1}
        pq = [(h(s), s)]
        closed = set()
        while pq:
            _, n = heapq.heappop(pq)
            if n in closed:
                continue
            if n == g:
                path = []
                while n != -1:
                    path.append(n)
                    n = parent[n]
                return path[::-1]
            closed.add(n)
            for m, (w, _) in self.adj[n].items():
                c = g_cost[n] + w
                if c < g_cost.get(m, np.inf):
                    g_cost[m] = c
                    parent[m] = n
                    heapq.heappush(pq, (c + h(m), m))
        return None

    def _remove_edge(self, a, b):
        self.adj[a].pop(b, None)
        self.adj[b].pop(a, None)

    def _solve(self, qs, qg):
        if not self.p["reuse_roadmap"]:
            self._reset()
        s = self._add_node(qs)
        g = self._add_node(qg)
        rounds = 0
        while not self.timed_out():
            path = self._astar(s, g)
            while path is not None and self.p["lazy"]:
                # check the (still unknown) edges of the candidate path
                bad = None
                for a, b in zip(path[:-1], path[1:]):
                    edge = self.adj[a][b]
                    if edge[1] == VALID:
                        continue
                    if self.env.edge_valid(self.nodes[a], self.nodes[b], check_endpoint=False):
                        edge[1] = VALID
                    else:
                        bad = (a, b)
                        break
                if bad is None:
                    break
                self._remove_edge(*bad)
                if self.timed_out():
                    path = None
                    break
                path = self._astar(s, g)
            if path is not None:
                t = self.elapsed()
                return PlanResult(True, self.nodes[path], t, t, 0, len(self.nodes),
                                  info=dict(rounds=rounds))
            # grow the roadmap
            rounds += 1
            added = 0
            while added < self.p["batch"] and not self.timed_out():
                q = self.env.sample(self.rng)
                if self.env.is_valid(q):
                    self._add_node(q)
                    added += 1
        return self.fail(len(self.nodes), rounds=rounds)


class LazyPRM(PRM):
    name = "lazy_prm"
    defaults = dict(PRM.defaults, lazy=True)
