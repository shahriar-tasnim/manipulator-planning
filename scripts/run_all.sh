#!/usr/bin/env bash
# Regenerate every result in the repo:
#   results/<robot>/   benchmark (all planners x scenes, 10 seeds) + smoothing comparison
#   results/overview.md, overview.png   cross-robot summary
#   docs/data/         robot meshes, scenes and executed runs for the 3D viewer
# Takes about 2 hours on 2 cores. ROBOTS="xarm7 panda" limits it to some arms.
set -euo pipefail
cd "$(dirname "$0")/.."
ROBOTS="${ROBOTS:-xarm7 panda ur5e iiwa14 gen3}"
for r in $ROBOTS; do
  python scripts/benchmark.py --robot "$r" --out "results/$r"
  python scripts/compare_smoothing.py --robot "$r" --out "results/$r"
done
python scripts/overview.py
python scripts/export_web.py --robots ${ROBOTS// /,}
