import numpy as np
import pytest

from mpbench.env import path_length
from mpbench.planners import PLANNERS, make_planner
from mpbench.planners.seeded_stomp import resample, stomp_smooth
from mpbench.smoothing import shortcut

# planners that reliably solve the xArm7 tabletop query within the limit
SOLVERS = ["rrt_connect", "rrt_star", "lazy_prm", "prm", "stomp", "rrt_connect_stomp", "astar", "weighted_astar"]


def test_registry_has_all_eleven():
    assert len(PLANNERS) == 11


@pytest.mark.parametrize("name", SOLVERS)
def test_planner_returns_a_collision_free_path(tabletop, name):
    env = tabletop.env
    params = {"refine_time": 0.5} if "rrt_star" in name else {}
    res = make_planner(name, env, **params).plan(tabletop.q_start, tabletop.q_goal, time_limit=20, seed=0)
    assert res.success, f"{name} found no path"
    assert np.allclose(res.path[0], tabletop.q_start) and np.allclose(res.path[-1], tabletop.q_goal)
    assert env.path_valid(res.path)
    assert res.time_to_first <= res.total_time + 1e-9


def test_planners_fail_cleanly_when_out_of_time(tabletop):
    res = make_planner("dijkstra", tabletop.env).plan(tabletop.q_start, tabletop.q_goal, time_limit=0.3, seed=0)
    assert not res.success and res.path is None


def test_grid_search_is_deterministic(tabletop):
    a, b = (make_planner("weighted_astar", tabletop.env).plan(tabletop.q_start, tabletop.q_goal, seed=s) for s in (0, 7))
    assert a.success and np.array_equal(a.path, b.path)


def test_same_seed_same_rrt_connect_path(tabletop):
    a, b = (make_planner("rrt_connect", tabletop.env).plan(tabletop.q_start, tabletop.q_goal, seed=3) for _ in range(2))
    assert np.array_equal(a.path, b.path)


def test_shortcutting_shortens_and_stays_valid(tabletop):
    env = tabletop.env
    raw = make_planner("rrt_connect", env).plan(tabletop.q_start, tabletop.q_goal, seed=1).path
    short = shortcut(raw, env, rng=np.random.default_rng(0))
    assert path_length(short) <= path_length(raw) + 1e-9
    assert env.path_valid(short)


def test_stomp_smoothing_never_returns_an_invalid_path(tabletop):
    env = tabletop.env
    raw = make_planner("rrt_connect", env).plan(tabletop.q_start, tabletop.q_goal, seed=0).path
    short = shortcut(raw, env, rng=np.random.default_rng(0))
    smooth, info = stomp_smooth(env, short, seed=0, iters=30)
    assert env.path_valid(smooth)
    assert (smooth[0] == short[0]).all() and (smooth[-1] == short[-1]).all()
    assert info["iterations"] <= 30


def test_resample_keeps_every_vertex():
    path = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]])
    r = resample(path, 12)
    for v in path:
        assert np.any(np.all(np.isclose(r, v), axis=1))
    assert np.isclose(path_length(r), path_length(path))
