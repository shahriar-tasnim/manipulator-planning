"""Benchmark scenes: obstacles + a start/goal query for the end effector.

Obstacles are added with MjSpec, so any Menagerie arm can be dropped in.
Start and goal are given as tool-point positions + approach directions and
turned into joint configurations with IK, which keeps the scenes robot-agnostic.

Add your own scene by writing a function that takes a ScenePlan, and
registering it in SCENES.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from .env import OBSTACLE_PREFIX, PlanningEnv
from .robots import RobotConfig, get_robot

WOOD = (0.62, 0.45, 0.30, 1.0)
GREY = (0.55, 0.57, 0.60, 1.0)
RED = (0.80, 0.30, 0.25, 1.0)
BLUE = (0.25, 0.45, 0.75, 1.0)

DOWN = (0.0, 0.0, -1.0)
FORWARD = (1.0, 0.0, 0.0)


@dataclass
class ScenePlan:
    """What a scene function fills in."""
    obstacles: list = field(default_factory=list)   # (type, name, pos, size, rgba)
    start: tuple = None                              # (position, approach axis)
    goal: tuple = None
    camera: dict = field(default_factory=dict)       # lookat/distance/azimuth/elevation
    description: str = ""

    def box(self, name, center, half_size, rgba=GREY):
        self.obstacles.append(("box", name, center, half_size, rgba))

    def cylinder(self, name, center, radius, half_height, rgba=RED):
        self.obstacles.append(("cylinder", name, center, (radius, half_height, 0), rgba))


# ----------------------------------------------------------------- scenes ---
def tabletop(s: ScenePlan):
    s.description = "Move between the two sides of a table, over a divider and around clutter."
    s.box("table", (0.55, 0.0, 0.10), (0.22, 0.55, 0.10), WOOD)
    s.box("divider", (0.52, 0.0, 0.36), (0.19, 0.02, 0.16))
    s.cylinder("can_a", (0.40, -0.16, 0.30), 0.035, 0.10)
    s.cylinder("can_b", (0.62, 0.20, 0.32), 0.035, 0.12, BLUE)
    s.box("block", (0.66, -0.12, 0.26), (0.04, 0.04, 0.06), RED)
    s.start = ((0.50, -0.30, 0.30), DOWN)
    s.goal = ((0.50, 0.32, 0.30), DOWN)
    s.camera = dict(lookat=(0.45, 0.0, 0.35), distance=1.9, azimuth=150, elevation=-28)


def shelf(s: ScenePlan):
    s.description = "Take the gripper out of one shelf slot and put it into another."
    x0, x1, y = 0.50, 0.82, 0.42           # front, back, half-width
    xc, hx = (x0 + x1) / 2, (x1 - x0) / 2
    for i, z in enumerate((0.16, 0.46, 0.76, 1.06)):   # boards
        s.box(f"board{i}", (xc, 0.0, z), (hx, y, 0.012), WOOD)
    s.box("side_l", (xc, y, 0.61), (hx, 0.012, 0.45), WOOD)
    s.box("side_r", (xc, -y, 0.61), (hx, 0.012, 0.45), WOOD)
    s.box("middle", (xc, 0.0, 0.61), (hx, 0.012, 0.45), WOOD)
    s.box("back", (x1, 0.0, 0.61), (0.012, y, 0.45), WOOD)
    s.box("base", (xc, 0.0, 0.08), (hx, y, 0.08), WOOD)
    s.start = ((0.66, -0.21, 0.30), FORWARD)
    s.goal = ((0.66, 0.21, 0.60), FORWARD)
    s.camera = dict(lookat=(0.45, 0.0, 0.5), distance=2.0, azimuth=-40, elevation=-15)


def window(s: ScenePlan):
    s.description = "Narrow passage: reach through a small window in a wall."
    x, t = 0.44, 0.02                       # wall plane, half-thickness
    wy, z0, z1 = 0.16, 0.30, 0.60           # window half-width, bottom, top
    W, H = 0.65, 1.0                        # wall half-width, height
    s.box("wall_left", (x, (wy + W) / 2, H / 2), (t, (W - wy) / 2, H / 2))
    s.box("wall_right", (x, -(wy + W) / 2, H / 2), (t, (W - wy) / 2, H / 2))
    s.box("wall_low", (x, 0.0, z0 / 2), (t, wy, z0 / 2))
    s.box("wall_high", (x, 0.0, (z1 + H) / 2), (t, wy, (H - z1) / 2))
    s.box("target_stand", (0.68, 0.0, 0.17), (0.06, 0.06, 0.17), WOOD)
    s.start = ((0.10, -0.42, 0.35), DOWN)
    s.goal = ((0.62, 0.0, 0.44), FORWARD)
    s.camera = dict(lookat=(0.3, -0.05, 0.4), distance=1.9, azimuth=-45, elevation=-28)


SCENES = {"tabletop": tabletop, "shelf": shelf, "window": window}


# ------------------------------------------------------------------ build ---
@dataclass
class Scene:
    name: str
    robot: RobotConfig
    model: mujoco.MjModel
    env: PlanningEnv
    q_start: np.ndarray
    q_goal: np.ndarray
    plan: ScenePlan


def build_model(robot: RobotConfig, plan: ScenePlan, pad: float = 0.0) -> mujoco.MjModel:
    """Compile robot + obstacles. pad > 0 grows every obstacle by `pad` metres
    and gives the floor a contact margin (used for padded collision checks)."""
    spec = mujoco.MjSpec.from_file(str(robot.xml_path))
    if robot.gripper_site:
        # the 2F-85's contact settings (elliptic cones, impratio 10) for stable fingers
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        spec.option.impratio = 10
        spec.attach(mujoco.MjSpec.from_file(str(robot.gripper_xml)), prefix="gripper_",
                    site=spec.site(robot.gripper_site))
    for body in spec.worldbody.bodies:          # the arm's root body: mount position
        body.pos = np.asarray(body.pos) + robot.base_pos
    # Gravity compensation on the arm so the position servos track cleanly.
    for body in spec.bodies:
        if body.name and body.name != "world":
            body.gravcomp = 1.0
    # Links mounted on a fixed base: MuJoCo's parent filter does not apply when
    # the parent is welded to the world, so a shoulder resting on its base (Gen3)
    # or sitting millimetres above the floor (UR5e) would count as a collision.
    # Exclude those pairs; the obstacles live on their own body and still collide.
    tmp = spec.compile()
    for b in range(1, tmp.nbody):
        par = tmp.body_parentid[b]
        if tmp.body_jntnum[b] > 0 and tmp.body_weldid[par] == 0:
            for other in {0, par}:
                ex = spec.add_exclude()
                ex.bodyname1, ex.bodyname2 = tmp.body(other).name or "world", tmp.body(b).name
    wb = spec.worldbody.add_body()
    wb.name = "obstacles"
    for kind, name, pos, size, rgba in plan.obstacles:
        g = wb.add_geom()
        g.name = OBSTACLE_PREFIX + name
        g.type = mujoco.mjtGeom.mjGEOM_BOX if kind == "box" else mujoco.mjtGeom.mjGEOM_CYLINDER
        g.pos = pos
        size = np.array(size, float)
        if kind == "box":
            size += pad
        else:                       # cylinder: radius, half-height
            size[:2] += pad
        g.size = size
        g.rgba = rgba
    spec.visual.map.shadowclip = 0.5      # avoids shadow-map streaks
    spec.visual.quality.shadowsize = 4096
    spec.visual.global_.offwidth = 1920
    spec.visual.global_.offheight = 1080
    model = spec.compile()
    if pad > 0:
        planes = model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE
        model.geom_margin[planes] = pad
    return model


_QUERY_CACHE: dict = {}


def load_scene(scene: str = "tabletop", robot: str = "xarm7", **env_kwargs) -> Scene:
    rcfg = get_robot(robot)
    plan = ScenePlan()
    SCENES[scene](plan)
    model = build_model(rcfg, plan)
    padding = env_kwargs.pop("padding", 0.01)
    check_model = build_model(rcfg, plan, pad=padding)
    env = PlanningEnv(model, rcfg.joint_names, rcfg.ee_body, rcfg.ee_offset,
                      approach_axis=rcfg.approach_axis, q_home=rcfg.home,
                      padding=padding, check_model=check_model, **env_kwargs)
    key = (robot, scene, padding)
    if key not in _QUERY_CACHE:
        rng = np.random.default_rng(1)
        qs = env.ik(*plan.start, rng=rng)
        if qs is None:
            qs = env.ik(*plan.start, rng=rng, restarts=400)
        qg = env.ik(*plan.goal, rng=rng)
        if qg is None:
            qg = env.ik(*plan.goal, rng=rng, restarts=400)
        if qs is None or qg is None:
            raise RuntimeError(f"IK found no collision-free start/goal for {robot} in '{scene}'.")
        _QUERY_CACHE[key] = (qs, qg)
    qs, qg = _QUERY_CACHE[key]
    env.n_checks = 0
    return Scene(scene, rcfg, model, env, qs.copy(), qg.copy(), plan)
