# Manipulator planning in MuJoCo

[![tests](https://github.com/shahriar-tasnim/manipulator-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/shahriar-tasnim/manipulator-planning/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue)
![MuJoCo](https://img.shields.io/badge/physics-MuJoCo-1240e0)

A readable benchmark of **11 motion planners** on **5 real robot arms** from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), in
**3 scenes**, with **3 kinds of post-processing**. Every plan is time-parameterised
and executed on the arm's own position servos with full MuJoCo physics, and every
combination is in the results and the 3D viewer.

![Five arms doing the same shelf task](results/media/hero.gif)

**[Open the 3D viewer](https://shahriar-tasnim.github.io/manipulator-planning/)**: pick any
arm × scene × planner × post-processing and orbit around the recorded simulation.
**[2D concepts](https://shahriar-tasnim.github.io/manipulator-planning/learn.html)**:
forward and inverse kinematics and joint-space search on a planar arm with up to six joints,
in an isometric 3D view.

## Highlights

From 1,245 benchmark runs and 600 executed post-processing runs:

* **RRT-Connect solved all 150 queries** on every arm, in 2 ms to 0.5 s (median). Shortcut, it is the practical default, as in MoveIt/OMPL.
* **Dimension decides.** The 6-joint UR5e was the easiest arm for every sampling planner (Lazy PRM: 10/10 on the shelf, against 0–3/10 on the 7-joint arms), and grid search without a heuristic (Dijkstra) solved nothing in seven dimensions.
* **Weighted A\* solved all 15 robot × scene queries**, and after shortcutting its paths were shorter than RRT-Connect's median in 14 of 15. A grid search picks a better route; shortcutting can straighten a route but not swap it.
* **Shortcutting beats STOMP as a smoother.** STOMP from the raw path was never shorter than shortcutting (0 of 150 paired queries) and its motions took 2.5× as long. Shortcutting first and then STOMP saved a median 0.7 % of path length for ~1.8 s of extra computation, against ~50 ms for shortcutting.
* **No executed run touched an obstacle**, and the arms tracked their plans to within about 0.01 rad.

## Who it's for

This is a test bench, not a planner for a real robot: it doesn't drive hardware, talk to
ROS/MoveIt or read sensors. It helps you understand planners and decide which one to use
there. Pick the line that fits you:

**Learning motion planning: nothing to install.** Open the
[2D playground](https://shahriar-tasnim.github.io/manipulator-planning/learn.html): drag a
6-joint arm, solve inverse kinematics, and watch Dijkstra give up in six dimensions while
RRT-Connect finds a path in milliseconds. Then open the
[3D viewer](https://shahriar-tasnim.github.io/manipulator-planning/) to see the same planners
on five real arms, and click the results matrix to replay where each one fails. Both pages
work as lecture demos.

**Choosing a planner for your arm.** Benchmark the arm and a scene like your workcell, then
take the winner and its settings to MoveIt or OMPL:

```bash
# your robot: see "Optional: try a different robot" below; your scene: see "Extending it"
python scripts/benchmark.py --robot panda --scenes shelf --planners rrt_connect,lazy_prm --trials 30 --out results/mine
```

**Testing a new planner.** Write it as one class (see [Extending it](#extending-it)) and it
gets the same collision checker, time limit, seeds and shortcutting as the 11 built in, so
the comparison is fair from the first run. Add its name to `--planners` and read
`results/mine/summary.md`, with 95% intervals.

**Checking a claim, or scripting your own study.** Every run is one function call:

```python
from mpbench.scenes import load_scene
from mpbench.pipeline import run

scene = load_scene("shelf", "panda")
out = run(scene, "rrt_connect", seed=0, time_limit=10, do_shortcut=True, do_execute=False)
print(out.metrics["success"], out.metrics["time_to_first"], out.metrics["shortcut_length"])
```

Set `do_execute=True` to also run the path on the arm's servos in MuJoCo and get tracking
error and contacts. Read the [Benchmark protocol](#benchmark-protocol) before quoting numbers.

## What's inside

**Robots** (all from MuJoCo Menagerie; `--robot <name>` in every script; [add your own](#optional-try-a-different-robot))

| robot | model | joints | tool |
|---|---|---|---|
| `xarm7` | UFACTORY xArm7 | 7 | xArm gripper |
| `panda` | Franka Emika Panda | 7 | Franka hand |
| `ur5e` | Universal Robots UR5e | 6 | Robotiq 2F-85, attached at the flange |
| `iiwa14` | KUKA LBR iiwa 14 | 7 | Robotiq 2F-85; mounted 15 cm further back |
| `gen3` | Kinova Gen3 | 7 | Robotiq 2F-85 |

**Planners** (plain Python, each file under 200 lines; MuJoCo does kinematics and collision checks)

| planner | family | idea in one line |
|---|---|---|
| `rrt` | sampling, single-query | grow one tree from the start, biased towards the goal |
| `rrt_connect` | sampling, single-query | grow trees from both ends and greedily connect them |
| `rrt_star` | sampling, asymptotically optimal | RRT + choose-best-parent + rewiring; anytime |
| `informed_rrt_star` | sampling, asymptotically optimal | RRT* that, once it has a path, samples only where a better path can exist |
| `prm` | sampling, multi-query | random roadmap + A*, every edge checked when added |
| `lazy_prm` | sampling, multi-query | same roadmap, edges checked only when A* wants to use them |
| `stomp` | optimisation | gradient-free trajectory optimisation from a straight line (with random restarts) |
| `rrt_connect_stomp` | sampling + optimisation | RRT-Connect finds a path, STOMP refines it (optionally after shortcutting) |
| `dijkstra` | grid search | uniform-cost search on a 0.2 rad joint-space grid, one joint per step |
| `astar` | grid search | the same grid with an L1 distance-to-goal heuristic; shortest grid path |
| `weighted_astar` | grid search | A* trusting the heuristic 3×: much faster, longer paths |

**Scenes** (start and goal are tool-point positions + approach directions, solved with IK, so every scene works for every arm)

| scene | task | what makes it hard |
|---|---|---|
| `tabletop` | move the gripper over a divider, among cans and a block | easy: lots of free space |
| `shelf` | take the gripper out of a lower cubby and into an upper one | the arm has to back out, reconfigure and go in again |
| `window` | reach from beside the robot through a 32 × 30 cm hole in a wall | a narrow passage in a 6–7-D configuration space |

**Post-processing**: random **shortcutting**, seeded **STOMP** (on its own or after
shortcutting), a **time-parameteriser** (cubic spline with velocity/acceleration
limits, collision-checked, with an exact stop-and-go fallback), and **execution** on
the arm's position servos with velocity feed-forward.

## Install

```bash
git clone https://github.com/shahriar-tasnim/manipulator-planning.git
cd manipulator-planning
pip install -e .                    # mujoco, numpy, scipy, matplotlib, opencv-python
bash setup_assets.sh                # sparse-clones the five arms + Robotiq 2F-85 from Menagerie
```

Already have Menagerie? `export MENAGERIE_PATH=/path/to/mujoco_menagerie`. Videos need
`ffmpeg` on the PATH.

## Quick start

```bash
# one planner, one scene, one arm -> stats in the terminal + results/demo_*.mp4
python scripts/demo.py --robot ur5e --scene shelf --planner rrt_connect --shortcut

# watch it live in a MuJoCo window (on your own machine; macOS: mjpython)
python scripts/view.py --robot gen3 --scene window --planner weighted_astar --shortcut
python scripts/view.py --scene window --planner rrt_connect_stomp --param shortcut_first=true

# planner parameters from the command line
python scripts/demo.py --scene tabletop --planner informed_rrt_star --param refine_time=5 --time-limit 15

# all planners side by side -> results/compare_<scene>.mp4
python scripts/compare_video.py --robot panda --scene shelf --shortcut

# benchmark one arm (~12 min on 2 cores) -> results/<robot>/benchmark.csv, summary.md, benchmark.png
python scripts/benchmark.py --robot iiwa14 --out results/iiwa14

# shortcutting vs STOMP on identical RRT-Connect paths -> results/<robot>/smoothing.*
python scripts/compare_smoothing.py --robot xarm7 --out results/xarm7

# everything: all arms, the overview and the viewer data (~1.5 h on 2 cores)
bash scripts/run_all.sh
```

## Benchmark protocol

What a run has to do to count as solved, and what is held equal so the planners can be compared.

**The query.** Each arm × scene pair has one start and one goal for the tool. Inverse
kinematics turns them into joint angles once, with a fixed random seed, and rejects any
solution in collision. Every planner then solves exactly that pair of joint configurations.

**A run counts as solved** when the planner returns a path within the 10 s limit and:

* every waypoint is within the joint limits and free of collisions, both with obstacles
  and between the arm's own links, with every obstacle grown by 1 cm;
* every straight segment between waypoints passes the same check at steps of at most
  0.025 rad per joint, so a path can't jump through an obstacle between two valid waypoints.

The benchmark itself doesn't run the paths in physics. As a separate check, 900 planned
paths (the post-processing comparison and the viewer data) were time-parameterised and
executed on the arms' servos in MuJoCo: none touched an obstacle, and the largest tracking
error was 0.0076 rad.

**Held equal for every planner**

| | |
|---|---|
| Collision checker | one `PlanningEnv` per arm and scene: same model, padding and edge resolution, so collision-check counts compare across planners |
| Time budget | 10 s per run. RRT\* and Informed RRT\* keep improving for up to 2 s after their first path, inside the same 10 s; time to first path and total time are recorded separately |
| Trials | seeds 0–9 for every randomised planner. Dijkstra, A\* and weighted A\* have no randomness and run once |
| Post-processing | the same 300 shortcutting iterations, seeded by the run's seed. Lengths are reported before and after, so smoothing can't hide a poor planner |
| Parameters | each planner's defaults (`defaults = dict(...)` in `mpbench/planners/`); none was tuned per arm or scene |
| Machine | all timings from one 2-core cloud machine |

**What is reported**

* **Success rate** counts every run, failures included, with a 95% Wilson interval
  ([`mpbench/stats.py`](mpbench/stats.py)). With 10 or 50 runs the interval is wide:
  7/50 means anywhere from 7% to 26%.
* **Time to first path, path length and collision checks** are medians over the successful
  runs (with the interquartile range in the charts). `benchmark.csv` also records total
  time, path length at the tool, clearance and waypoints for every run.
* **Collision checks** measure effort independently of the computer. Wall-clock times only
  compare within one machine, so rerun on yours before comparing with these numbers.

**How to read the comparisons**

* **Compare success rates with their intervals.** In the window scene Informed RRT\* solved
  18/50 and RRT\* 15/50, but the intervals (24–50% and 19–44%) overlap almost completely, so
  this doesn't show that informed sampling helps there. Overlap doesn't prove two planners
  are equal either: for a claim, run more seeds or a two-proportion test.
* **Medians come from different subsets** when success rates differ: a planner that only
  solves the easy seeds can look fast.
* **For time or path length**, use a rank test (Mann–Whitney U) on
  `results/<robot>/benchmark.csv` rather than comparing medians by eye.

**Limits**

* **One query per arm and scene.** A different start or goal, or a slightly moved obstacle,
  can change a planner's result. Standard suites such as OMPL's Planner Arena and
  MotionBenchMaker use many queries per scene.
* **One time limit.** Rankings, in the window scene especially, may change with more time.
* **Default parameters.** A tuned PRM or RRT\* might do better; this compares the planners
  as configured here.
* **One grid resolution** (0.2 rad) for Dijkstra and A\*; their results depend on it.

More trials, a longer limit or longer refinement:

```bash
python scripts/benchmark.py --robot panda --trials 30 --time-limit 30 --refine-time 5 --out results/panda_30s
```

## Results

![Success heatmap](results/overview.png)

Solved runs over all five arms (10 seeds × 5 arms = 50 runs; grid planners have no
randomness and run once per arm), the 95% interval for the success rate, and the median
time to the first path. See [Benchmark protocol](#benchmark-protocol) for what counts as solved.

| planner | tabletop | shelf | window |
|---|---|---|---|
| RRT | 40/50 (67–89%) · 814 ms | 7/50 (7–26%) · 992 ms | 2/50 (1–13%) · 2.5 s |
| RRT-Connect | 50/50 (93–100%) · 2 ms | 50/50 (93–100%) · 45 ms | 50/50 (93–100%) · 188 ms |
| RRT* | 44/50 (76–94%) · 42 ms | 37/50 (60–84%) · 1.3 s | 15/50 (19–44%) · 2.7 s |
| Informed RRT* | 43/50 (74–93%) · 33 ms | 37/50 (60–84%) · 1.3 s | 18/50 (24–50%) · 2.7 s |
| PRM | 47/50 (84–98%) · 1.1 s | 8/50 (8–29%) · 3.1 s | 4/50 (3–19%) · 4.5 s |
| Lazy PRM | 50/50 (93–100%) · 211 ms | 17/50 (22–48%) · 1.5 s | 8/50 (8–29%) · 1.4 s |
| STOMP | 50/50 (93–100%) · 379 ms | 0/50 (0–7%) | 0/50 (0–7%) |
| RRT-Connect + STOMP | 50/50 (93–100%) · 2 ms | 50/50 (93–100%) · 53 ms | 50/50 (93–100%) · 174 ms |
| Dijkstra | 0/5 (0–43%) | 0/5 (0–43%) | 0/5 (0–43%) |
| A* | 5/5 (57–100%) · 89 ms | 2/5 (12–77%) · 7.0 s | 4/5 (38–96%) · 5.5 s |
| Weighted A* | 5/5 (57–100%) · 53 ms | 5/5 (57–100%) · 643 ms | 5/5 (57–100%) · 763 ms |

Per-arm tables, path lengths and post-processing: [`results/overview.md`](results/overview.md),
and `results/<robot>/` for the raw CSVs and per-arm charts. 10 s limit, RRT* variants
refine for 2 s after their first path; timings from a 2-core cloud machine, so rerun
before comparing with your own.

What the numbers show:

* **RRT-Connect is the workhorse.** Its raw paths wander (xArm7 shelf: 16 rad), but
  shortcutting halves them.
* **Plain RRT fails once the goal is hard to approach.** Goal biasing keeps extending
  the node nearest the goal in joint space, and that node is usually blocked. A second
  tree from the goal (RRT-Connect) removes the problem.
* **RRT\*/Informed RRT\* give the shortest raw paths** but find their first path later
  and spend hundreds of thousands of collision checks rewiring. Informed sampling helps
  most on the tabletop (xArm7: 3.3 → 1.9 rad).
* **PRM struggles with narrow passages**: uniform samples rarely land inside a cubby or
  the window. Lazy PRM builds the same roadmap with roughly 15–40× fewer collision checks.
* **STOMP is a local optimiser.** From a straight line it solves the tabletop and nothing
  else; it is a smoother, not a planner.
* **Arms differ.** The UR5e (6 joints) was easiest for every sampling planner. The long
  iiwa 14 and the Gen3 were hardest in the window (RRT\*, PRM: 0/10), where the wrist
  has to thread the hole.

## Shortcutting vs STOMP

`scripts/compare_smoothing.py` takes the *same* RRT-Connect path for each seed and
post-processes it four ways, then time-parameterises and executes each result.
Over 150 paired queries (5 arms × 3 scenes × 10 seeds):

| method | shorter than shortcutting | motion time vs shortcutting | post-processing (median) |
|---|---|---|---|
| STOMP from the raw path | 0 of 150 | 2.5× longer on average | 2.9 s |
| shortcut, then STOMP | 91 of 150 (median 0.7 %, top 10 %: ≥ 16 %) | faster in 45, slower in 60 | 1.8 s |
| shortcut only | – | – | **47 ms** |

* **STOMP cannot remove a detour.** It moves the path in small steps, and every
  straighter version of a long detour passes through an obstacle, so it only rounds off
  corners. Shortcutting jumps straight across.
* **After shortcutting it helps a little**: slightly shorter paths and a few millimetres
  more clearance in 88 of 150 runs, but no faster motion, for ~40× the time.
* **Plain STOMP could not refine a collision-free path at all.** It scores rollouts on
  obstacle cost only, and its noise grows with the number of waypoints (a nominal 0.1 rad
  becomes ~6 rad mid-path at 84 waypoints). The seeded version normalises the noise and
  adds each waypoint's acceleration to the rollout scores (as ROS's STOMP does), plus a
  CHOMP-style length term (`w_length=0.05`; `--param w_length=0` for pure STOMP).
* 600 executions, 0 contacts. Per-arm tables: `results/<robot>/smoothing.md`.

## Grid search: Dijkstra and A*

`dijkstra`, `astar` and `weighted_astar` search a 0.2 rad grid in joint space, stepping
one joint at a time (12–14 neighbours). The grid is never stored; points are created as
the search reaches them, collision-checked when generated and their edges checked lazily.

* **Dimension defeats uninformed search.** A 2-joint arm has about a thousand grid points
  at 0.2 rad; a 7-joint arm about 3 × 10¹⁰. Dijkstra expanded 6,000–9,000 points a
  second and solved nothing (0/15).
* **The heuristic does the work.** A* returns the shortest grid path but must expand
  every point whose cost plus estimate is below that length; it solved 11 of 15.
  Weighting the heuristic 3× solved all 15, in 8 ms to 1.5 s.
* **Grid paths take better routes**: after shortcutting, weighted A* beat RRT-Connect's
  median path length in 14 of 15 cases (Gen3 shelf: 4.1 vs 9.7 rad).
* **RRT-Connect is still the practical choice**: faster on every query, and probabilistically
  complete, whereas grid search is only *resolution complete*.

## 3D viewer and 2D concepts

[`docs/index.html`](docs/index.html) replays the recorded simulations in three.js with
the real arm meshes, physically based materials and soft shadows. It loads:

* `docs/data/robots/<robot>.json`: the MuJoCo kinematic tree and the visual meshes,
  decimated to ~40k triangles per arm;
* `docs/data/runs/<robot>_<scene>.json`: for every planner, the seed-0 plan executed three
  ways (raw, shortcut, shortcut + STOMP), as joint angles at 30 fps from the physics
  simulation, with their metrics;
* `docs/data/results.json`: the benchmark medians behind the success matrix.

Nothing is simulated in the browser. `python scripts/export_web.py` regenerates the data
(needs `pip install -e ".[web]"`). To view it locally: `python -m http.server -d docs`
and open http://localhost:8000. [`docs/learn.html`](docs/learn.html) is a separate,
self-contained page on a planar arm with 2–6 joints, drawn in an isometric 3D view (or top-down):
forward kinematics with the DH table and frames, inverse kinematics (closed form for 2 joints,
damped least squares with an optional hand-angle row for 3–6), and Dijkstra, A\*, weighted A\*
and RRT-Connect in joint space. With 2 joints it shows the whole configuration space; with more
it shows a 2-D slice and, as in the benchmark, Dijkstra and A\* run out of budget on 6 joints
while weighted A\* and RRT-Connect solve it.

## Repository layout

```
mpbench/
  robots.py         robot configs: Menagerie model, joints, tool point, gripper, mount
  scenes.py         obstacle scenes built with MjSpec + IK-solved start/goal
  env.py            PlanningEnv: sampling, collision/edge checks, FK, IK, proximity cost,
                    exact obstacle distance
  planners/         base.py, rrt.py, rrt_star.py, prm.py, stomp.py, seeded_stomp.py, grid.py
  smoothing.py      shortcutting, time parameterisation
  sim.py            execute a trajectory on the arm's position servos
  pipeline.py       plan -> shortcut -> time-parameterise -> execute, with metrics
  render.py         offscreen rendering, path trail, MP4 writer
  stats.py          Wilson confidence interval for success rates
scripts/            demo, view, compare_video, benchmark, compare_smoothing,
                    overview, export_web, run_all.sh
tests/              pytest suite (every arm × scene, every planner family, execution)
results/            overview.md/.png, <robot>/ benchmark + smoothing, media/
docs/               3D viewer (index.html + data/), 2D concepts (learn.html)
```

## Design notes

* **Collision checking** = set joint angles, `mj_kinematics`, `mj_collision`, `ncon > 0`:
  about 10–30 µs per check. Edges are checked every 0.025 rad, midpoint first.
* **1 cm safety padding.** Checks run on a copy of the scene with every obstacle grown by
  1 cm. Without it, shortcut paths graze obstacles between checked states and the arm's
  few-millimetre tracking error turns that into contact. Obstacles are grown rather than
  given a contact margin because MuJoCo's box-box collider ignores margins.
* **Grippers.** The UR5e, iiwa 14 and Gen3 ship without a hand in Menagerie, so a Robotiq
  2F-85 is attached at the flange with `MjSpec.attach`; the tool point is its pinch point.
  Without it, the bare wrist itself would have to enter the cubby or the window.
* **Mounting.** The iiwa 14 is mounted 15 cm further back: from the shared mount point the
  window goal is inside its minimum reach (the elbow cannot fold the wrist closer than
  ~0.41 m to the shoulder).
* **Contacts with the base.** MuJoCo skips parent-child contacts except when the parent is
  welded to the world, so a first link resting on its base (Gen3) or millimetres above the
  floor (UR5e) counted as a collision. Those pairs are excluded; the obstacles live on
  their own body and still collide with every link.
* **Joint limits**: ±2π joints are clamped to ±π for planning.
* **STOMP's cost** uses a model copy where obstacles get a 5 cm contact margin, so
  `mj_collision` reports near-misses with their signed distance. The exact distance used
  in the results (`PlanningEnv.obstacle_distance`) comes from `mj_geomDistance`.
* **Execution**: gravity compensation on the arm bodies and a velocity feed-forward term
  on the servo target (`ctrl = q_ref + kv/kp · qd_ref`).

## Optional: try a different robot

The planners work in joint space with any number of joints, and the scenes are tool
positions solved with IK, so adding an arm is one config entry. Tests, benchmark,
overview and 3D viewer all pick it up from there.

**1. Get the model.** For an arm in [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(for example `universal_robots_ur10e` or `franka_fr3`), add its folder name to the
`git sparse-checkout set` line in `setup_assets.sh` and run `bash setup_assets.sh` again.
For your own robot, use an MJCF file with a floor and a **position actuator on every arm
joint** (execution drives the arm through those servos); convert a URDF to MJCF first and
add the actuators.

**2. Look up the names** of its joints, bodies, sites and home pose:

```bash
python -c "
import mujoco; m = mujoco.MjModel.from_xml_path('third_party/mujoco_menagerie/universal_robots_ur10e/scene.xml')
print('joints:', [m.joint(i).name for i in range(m.njnt)])
print('bodies:', [m.body(i).name for i in range(m.nbody)])
print('sites:', [(m.site(i).name, m.body(m.site_bodyid[i]).name, m.site_pos[i]) for i in range(m.nsite)])
print('home:', m.key_qpos[0] if m.nkey else None)"
```

**3. Add a `RobotConfig`** to `ROBOTS` in `mpbench/robots.py`:

```python
"ur10e": RobotConfig(
    name="ur10e",
    label="UR10e",                                  # shown in tables and the viewer
    scene_xml="universal_robots_ur10e/scene.xml",   # relative to Menagerie, or an absolute path
    joint_names=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                 "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],
    ee_body="gripper_base",                  # body the tool point is attached to
    ee_offset=np.array([0.0, 0.0, 0.145]),   # tool point in that body's frame
    home=np.array([-1.571, -1.571, 1.571, -1.571, -1.571, 0.0]),  # IK prefers solutions near this
    gripper_site="attachment_site",          # optional: fit a Robotiq 2F-85 at this site
    base_pos=np.array([0.0, 0.0, 0.0]),      # optional: mount offset in metres
),
```

If the arm already has a hand, leave out `gripper_site` and point `ee_body`/`ee_offset` at
the point between its fingers. Set `approach_axis` if the tool's pointing direction is not
the body's z-axis.

**4. Check it:**

```bash
python scripts/demo.py --robot ur10e --scene tabletop --planner rrt_connect --shortcut
python scripts/view.py --robot ur10e --scene window --planner rrt_connect --shortcut
pytest          # the scene tests cover every robot in robots.py
```

If loading stops with *"IK found no collision-free start/goal"*:
* **bare wrist**: there is no gripper, so the wrist itself has to enter the cubby or window: set `gripper_site`;
* **out of reach**: the targets are too close or too far for the arm: move it with `base_pos` (as for the iiwa 14);
* **self-collision at rest**: neighbouring links touch. Contacts between the first link and its base are already excluded; add an `<exclude>` to the XML for other pairs.

**5. Benchmark it and add it to the results and the viewer:**

```bash
python scripts/benchmark.py --robot ur10e --out results/ur10e           # ~12 min on 2 cores
python scripts/compare_smoothing.py --robot ur10e --out results/ur10e   # ~3 min
python scripts/overview.py                                              # tables + heatmap for all arms
python scripts/export_web.py --robots ur10e                             # 3D viewer data (needs .[web])
```

The overview and the viewer read the robot list from `mpbench/robots.py` and
`docs/data/robots/index.json`, so the new arm appears next to the others with no further changes.

## Extending it

**A new planner:** subclass `Planner`, set `name` and `defaults`, implement
`_solve(q_start, q_goal)` returning a `PlanResult`, and register it in
`mpbench/planners/__init__.py`. Use only the `env` API:

```python
class MyPlanner(Planner):
    name = "my_planner"
    defaults = dict(step=0.5)

    def _solve(self, qs, qg):
        q = self.env.sample(self.rng)               # random configuration in limits
        self.env.is_valid(q)                        # collision-free + within limits?
        self.env.edge_valid(qs, q)                  # straight segment collision-free?
        self.env.proximity_cost(q)                  # smooth obstacle cost (for optimisers)
        while not self.timed_out(): ...
        return PlanResult(True, path, self.elapsed(), 0, 0, n_nodes)
```

**A new scene:** write a function that adds boxes/cylinders and sets `start`/`goal` as
`(position, approach_axis)`, then register it in `SCENES` (`mpbench/scenes.py`).

**A new robot:** see [Optional: try a different robot](#optional-try-a-different-robot).

## Tests

```bash
pip install -e ".[dev]" && pytest
```

With ROS 2 sourced, pytest also finds ROS's plugins; the two that break outside ROS's
own Python (`launch_testing`, `launch_ros`) are switched off in `pyproject.toml`. If another
one fails to load, run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest`.

The suite loads every arm in every scene (checking IK hits the targets), runs each planner
family on the tabletop and checks the paths are collision-free, checks determinism, shortcutting
and STOMP validity, and executes a plan in simulation without contact. GitHub Actions runs it
on Python 3.10 and 3.12.

## Ideas to try next

* **BIT\* / AIT\***: batch-informed search, often better path quality per second than RRT*.
* **CHOMP or TrajOpt**: gradient-based optimisation; `mj_geomDistance` gives the closest
  points and `mj_jac` the gradient.
* **A STOMP cost from exact distances**, so box-box near-misses count too.
* **KD-tree nearest neighbours** once trees pass ~20k nodes.
* **Constraints**: keep the gripper upright by projecting samples onto the constraint manifold.
* **Your real cell**: build the scene from your workcell and compare with MoveIt on the real arm.

## Credits and licence

Code: MIT (see [LICENSE](LICENSE)). Robot and gripper models: [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(UFACTORY xArm7, Franka Emika Panda, Universal Robots UR5e, KUKA LBR iiwa 14, Kinova Gen3,
Robotiq 2F-85), each under its own licence; they are downloaded by `setup_assets.sh`, and
the decimated meshes in `docs/data/robots/` keep those licences.
