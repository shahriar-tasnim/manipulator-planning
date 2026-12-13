"""Planner registry."""
from .base import Planner, PlanResult
from .grid import GridAStar, GridDijkstra, GridWeightedAStar
from .prm import PRM, LazyPRM
from .rrt import RRT, RRTConnect
from .rrt_star import InformedRRTStar, RRTStar
from .seeded_stomp import SeededSTOMP
from .stomp import STOMP

PLANNERS = {cls.name: cls for cls in (RRT, RRTConnect, RRTStar, InformedRRTStar, PRM, LazyPRM, STOMP,
                                         SeededSTOMP, GridDijkstra, GridAStar,
                                         GridWeightedAStar)}


def make_planner(name: str, env, **params) -> Planner:
    try:
        cls = PLANNERS[name]
    except KeyError:
        raise KeyError(f"Unknown planner '{name}'. Options: {sorted(PLANNERS)}") from None
    return cls(env, **params)


__all__ = ["PLANNERS", "make_planner", "Planner", "PlanResult"]
