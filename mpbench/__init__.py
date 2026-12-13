"""mpbench: compare manipulator path planners in MuJoCo."""
import os
import sys

# Headless rendering by default on Linux (set MUJOCO_GL=glfw for a window).
# Must happen before mujoco is imported anywhere.
if sys.platform.startswith("linux") and "DISPLAY" not in os.environ:
    os.environ.setdefault("MUJOCO_GL", "egl")
