"""Robot definitions.

Each robot points at a model in MuJoCo Menagerie
(https://github.com/google-deepmind/mujoco_menagerie). To plug in another arm,
add an entry here: the planners only need the joint names, an end-effector
body and a tool-point offset.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def menagerie_path() -> Path:
    """Location of mujoco_menagerie. Override with the MENAGERIE_PATH env var."""
    env = os.environ.get("MENAGERIE_PATH")
    path = Path(env) if env else PROJECT_ROOT / "third_party" / "mujoco_menagerie"
    if not path.exists():
        raise FileNotFoundError(
            f"MuJoCo Menagerie not found at {path}. Run ./setup_assets.sh "
            "or set MENAGERIE_PATH to your clone."
        )
    return path


@dataclass
class RobotConfig:
    name: str
    scene_xml: str                 # relative to the menagerie root
    joint_names: list[str]         # joints the planner controls (in order)
    ee_body: str                   # body the tool is attached to
    ee_offset: np.ndarray          # tool-centre point in ee_body frame
    home: np.ndarray               # nominal configuration (used to rank IK solutions)
    approach_axis: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))
    gripper_site: str | None = None   # attach a Robotiq 2F-85 at this site of the arm
    base_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))   # where the arm is mounted
    label: str = ""                   # display name in tables and the viewer (default: name)

    @property
    def title(self) -> str:
        return self.label or self.name

    @property
    def gripper_xml(self) -> Path:
        return menagerie_path() / "robotiq_2f85" / "2f85.xml"

    @property
    def xml_path(self) -> Path:
        return menagerie_path() / self.scene_xml


ROBOTS: dict[str, RobotConfig] = {
    # UFACTORY xArm7 with its gripper (7-DoF)
    "xarm7": RobotConfig(
        name="xarm7",
        label="xArm7",
        scene_xml="ufactory_xarm7/scene.xml",
        joint_names=[f"joint{i}" for i in range(1, 8)],
        ee_body="xarm_gripper_base_link",
        ee_offset=np.array([0.0, 0.0, 0.16]),
        home=np.array([0.0, -0.247, 0.0, 0.909, 0.0, 1.156, 0.0]),
    ),
    # Franka Emika Panda with hand (7-DoF)
    "panda": RobotConfig(
        name="panda",
        label="Panda",
        scene_xml="franka_emika_panda/scene.xml",
        joint_names=[f"joint{i}" for i in range(1, 8)],
        ee_body="hand",
        ee_offset=np.array([0.0, 0.0, 0.1034]),
        home=np.array([0.0, 0.0, 0.0, -1.571, 0.0, 1.571, -0.785]),
    ),
    # The next three arms ship without a hand in Menagerie, so each gets a
    # Robotiq 2F-85 (also from Menagerie) at its tool flange. The tool point is
    # the gripper's pinch point, 0.145 m out along the gripper's z-axis.
    # Universal Robots UR5e (6-DoF)
    "ur5e": RobotConfig(
        name="ur5e",
        label="UR5e",
        scene_xml="universal_robots_ur5e/scene.xml",
        joint_names=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                     "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],
        ee_body="gripper_base",
        ee_offset=np.array([0.0, 0.0, 0.145]),
        home=np.array([-1.571, -1.571, 1.571, -1.571, -1.571, 0.0]),
        gripper_site="attachment_site",
    ),
    # KUKA LBR iiwa 14 (7-DoF). Mounted 15 cm further back: it is a long arm,
    # and from the shared mount point the window goal is inside its minimum
    # reach (the elbow cannot fold the wrist closer than ~0.41 m to the shoulder).
    "iiwa14": RobotConfig(
        name="iiwa14",
        label="iiwa 14",
        scene_xml="kuka_iiwa_14/scene.xml",
        joint_names=[f"joint{i}" for i in range(1, 8)],
        ee_body="gripper_base",
        ee_offset=np.array([0.0, 0.0, 0.145]),
        home=np.array([0.0, 0.785, 0.0, -1.571, 0.0, 0.0, 0.0]),
        gripper_site="attachment_site",
        base_pos=np.array([-0.15, 0.0, 0.0]),
    ),
    # Kinova Gen3 (7-DoF); its tool flange is Menagerie's pinch_site
    "gen3": RobotConfig(
        name="gen3",
        label="Gen3",
        scene_xml="kinova_gen3/scene.xml",
        joint_names=[f"joint_{i}" for i in range(1, 8)],
        ee_body="gripper_base",
        ee_offset=np.array([0.0, 0.0, 0.145]),
        home=np.array([0.0, 0.262, 3.142, -2.269, 0.0, 0.96, 1.571]),
        gripper_site="pinch_site",
    ),
}


def get_robot(name: str) -> RobotConfig:
    try:
        return ROBOTS[name]
    except KeyError:
        raise KeyError(f"Unknown robot '{name}'. Options: {sorted(ROBOTS)}") from None
