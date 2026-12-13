import numpy as np
import pytest

from mpbench.robots import ROBOTS
from mpbench.scenes import SCENES, load_scene


@pytest.mark.parametrize("robot", sorted(ROBOTS))
@pytest.mark.parametrize("scene", sorted(SCENES))
def test_every_robot_and_scene_has_a_valid_query(robot, scene):
    sc = load_scene(scene, robot)
    env = sc.env
    assert env.is_valid(sc.q_start) and env.is_valid(sc.q_goal)
    # IK put the tool point on the scene's start and goal targets
    for q, (pos, _) in ((sc.q_start, sc.plan.start), (sc.q_goal, sc.plan.goal)):
        assert np.linalg.norm(env.fk(q)[0] - np.asarray(pos)) < 3e-3


def test_obstacles_are_separate_from_the_robot(tabletop):
    env = tabletop.env
    assert len(env.obstacle_geoms) == len(tabletop.plan.obstacles)
    assert not env.robot_geom[env.obstacle_geoms].any()


def test_padding_makes_the_check_conservative(tabletop):
    env = tabletop.env
    # a free start pose is at least the padding away from every obstacle
    assert env.obstacle_distance(tabletop.q_start) >= env.padding - 1e-4
