import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mpbench  # noqa: E402,F401  (sets MUJOCO_GL for headless runs)
from mpbench.scenes import load_scene  # noqa: E402


@pytest.fixture(scope="session")
def tabletop():
    """xArm7 on the easiest scene; shared by most tests."""
    return load_scene("tabletop", "xarm7")
