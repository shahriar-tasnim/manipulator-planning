#!/usr/bin/env bash
# Fetch the robot models (xArm7, Panda, UR5e, iiwa 14, Gen3 and the Robotiq
# 2F-85 gripper) from MuJoCo Menagerie.
# Sparse checkout: only the folders we need (~120 MB instead of the full repo).
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p third_party
if [ ! -d third_party/mujoco_menagerie ]; then
  git clone --depth 1 --filter=blob:none --sparse \
    https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
fi
cd third_party/mujoco_menagerie
git sparse-checkout set ufactory_xarm7 franka_emika_panda universal_robots_ur5e \
  kuka_iiwa_14 kinova_gen3 robotiq_2f85
echo "Menagerie ready at $(pwd)"
