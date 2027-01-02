# Agentic ROS 2 BT

A VLM plans, a behavior tree executes, and anything that never changes is recorded once and replayed.

A single [I2RT YAM](https://github.com/i2rt-robotics/i2rt) arm in a simulated enclosure moves four cubes from a table
into a box. The project compares two ways of doing it:

| | `vlm_only` | `vlm_bt` |
|---|---|---|
| Decisions | The VLM chooses every move | The VLM writes a behavior tree once per environment |
| Pick | VLM, step by step | VLM finds the cubes, skills do the grasp |
| Drop | VLM, step by step | Planned and recorded the first time, then replayed |
| Box moved | Nothing special | Detected; the drop is recorded again |

## Results

Simulated YAM arm, Claude Opus 5.6. Each round is 7 new scenes, each run once by both policies. The grip fix below was made
between the rounds, so they are shown separately.

| | Round 1 `vlm_bt` | Round 1 `vlm_only` | Round 2 `vlm_bt` | Round 2 `vlm_only` |
|---|---|---|---|---|
| Cubes boxed | 27 of 28 | 28 of 28 | 28 of 28 | 28 of 28 |
| Mean time per scene | **51 s** | 127 s | **42 s** | 121 s |
| Mean VLM calls per scene | **3.0** | 26.1 | **2.3** | 26.0 |

![Time per scene, round 2](docs/results/round2/time.png)

- **The time saved is VLM thinking time.** The arm itself moves slightly longer with `vlm_bt` (25 s against 21 s).
- **Replaying the drop does not make the drop faster:** 2.0 s replayed, 2.0 s planned. Motion planning is already quick here.
  The gain comes from not asking the VLM about each move.
- **On success the two are about equal here.** The task is short and simple, and both nearly always finish it.
- **The one missed cube, in round 1, was this project's code, not the VLM's tree.** The grip direction ignored the box, so a
  finger hit its wall, and every retry used the same grip. Round 1 is reported unchanged.
- **The policies differ in more than the tree.** `vlm_bt` also uses higher-level skills. The stress suite below separates the two.
- The samples are small. Full tables: [round 1](docs/results/round1/report.md), [round 2](docs/results/round2/report.md).

### Stress suite: does a tree help on harder tasks?

Eight cubes sorted into two boxes, with faults injected during the run. Here both policies use **the same skills**;
`vlm_skills` asks the VLM before each one. Four scenes per row and policy.

| Faults per run | Right box, tree | Right box, `vlm_skills` | Time, tree | Time, `vlm_skills` |
|---|---|---|---|---|
| 0 | 32 of 32 | 32 of 32 | **136 s** | 162 s |
| 4 | 32 of 32 | 32 of 32 | **163 s** | 245 s |
| 8 | 28 of 32 | **32 of 32** | **195 s** | 352 s |

- **Reliability: the tree did not help, and at 8 faults it did worse.** When two cubes swapped places after the look, it put
  them in the wrong boxes and still reported success, in 2 of 4 runs. By the rules fixed in advance this counts against the tree.
- **Speed: the tree's lead grows with the number of faults,** because recovery is already written into it.
- **Safety: the tree stops within 0.16 s of an intrusion, `vlm_skills` after 0.88 s.** With a stop below the policies both take
  about 0.17 s, so that is where the stop belongs.
- **Approval: the static checker found 10 of 12 independent defects,** below the 90% set in advance.

[Results](docs/results/stress1/report.md), [protocol](docs/STRESS_SUITE.md).

### LIBERO basket tasks

Ten tasks ("pick up the X and place it in the basket") from two starting layouts, 20 runs per policy.

| | `vlm_bt` | `vlm_only` |
|---|---|---|
| Right item in, no wrong item | 19 of 20 | 20 of 20 |
| Mean time | **34 s** | 53 s |
| Mean VLM calls | **2.4** | 9.1 |

Success is about equal; the tree is faster because it asks the VLM less often. In the one failure the item stuck to the gripper,
and this project's code rejected the VLM's correct report of it. Not comparable with published LIBERO scores.
[Results](docs/results/libero1/report.md), [protocol](docs/LIBERO.md).

## Status

| Part | State |
|---|---|
| Behavior tree executor | Done; 68 tests pass against mock skills |
| Policies, experiment runner, report | Done; 75 tests pass with a fake VLM |
| Simulated YAM cell and skills | Done; scripted run with known cube poses boxed 40 of 40 cubes over 10 scenes |
| Web console | Done; 61 tests pass on fake runs |
| Stress suite: long tasks with faults, safety, plan approval | Done; first experiment, 48 runs |
| LIBERO basket tasks | Done; first comparison, 40 runs |
| LIBERO-Pro 2.0 mid-task disturbances | All 20 run; scripted check with known poses solved 37 of 40. One pilot case per policy. [Protocol](docs/LIBERO_PRO.md) proposed, comparison not run |

## How it works

```
overhead camera ──> VLM ──> behavior tree XML ──> validator ──> bt_executor
                     │  (first run in a new environment)            │
                     └── cube and box positions, every look ───────>│
                                                                    v
                                skills: home, approach, grasp, carry, place_at, replay
                                                                    │
                                                 MoveIt 2 ──> ros2_control ──> Gazebo
```

1. **First run:** the VLM sees the scene, says which segments are fixed and which vary, and writes the tree.
   The first drop is planned and recorded.
2. **Later runs:** the stored tree is reused. The VLM only finds the cubes, and the drop is replayed.
3. **New environment:** if the box has moved, a new tree is written and the drop is recorded again.

Policies never see simulator ground truth; only scene reset and scoring do. Grasps hold by friction, with no attaching tricks.

## Packages

| Package | Content |
|---|---|
| `agentic_bt_interfaces` | Actions and services shared by all parts |
| `yam_description` | Robot model, meshes, MoveIt configuration |
| `yam_sim` | Gazebo world, cameras, scene reset, ground truth |
| `yam_skills` | The arm's skills as ROS 2 actions |
| `bt_executor` | BehaviorTree.CPP runner and validator |
| `agentic_policy` | VLM client, both policies, experiment runner, report ([details](src/agentic_policy/README.md)) |
| `libero_bridge` | LIBERO's basket tasks behind the same skills ([details](src/libero_bridge/README.md)) |
| `agentic_web` | Web console, JSON API and log CLI ([details](src/agentic_web/README.md)) |

`docs/CONTRACT.md` defines every interface, frame and unit.

## Setup

Developed on Ubuntu 24.04 without a GPU, with ROS 2 Jazzy from RoboStack in a conda environment. These steps have not
been tried on a second machine yet. You also need `Xvfb` for camera rendering, and a logged-in
[Claude Code](https://code.claude.com/docs) CLI for real VLM calls.

```bash
micromamba create -n yam --override-channels \
  -c https://conda.anaconda.org/robostack-jazzy -c https://conda.anaconda.org/conda-forge \
  ros-jazzy-ros-base ros-jazzy-moveit ros-jazzy-moveit-py ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-behaviortree-cpp ros-jazzy-ros2-controllers ros-jazzy-pick-ik ros-jazzy-rosbag2-storage-mcap \
  ros-jazzy-xacro colcon-common-extensions compilers cmake ninja pkg-config pytest opencv pillow pydantic matplotlib-base
```

`scripts/env.sh` expects micromamba at `/root/micromamba`. Set `MAMBA_ROOT_PREFIX` and `MICROMAMBA` if yours is elsewhere.

```bash
export MICROMAMBA=$(which micromamba)
bash src/yam_sim/scripts/install_abseil_compat.sh   # older library needed by gz_ros2_control
source scripts/env.sh
colcon build && source install/setup.bash
```

## Run

In three terminals, each after `source scripts/env.sh`:

```bash
ros2 launch yam_sim cell.launch.py recordings_dir:=$PWD/recordings
```
```bash
ros2 launch bt_executor bt_executor.launch.py
```
```bash
ros2 run agentic_policy experiment --run-dir runs/exp1 --recordings-dir $PWD/recordings --seed 1 --video
```

Each `experiment` call runs one episode. Repeat it until none are left (`--list` shows them), then:

```bash
ros2 run agentic_policy report runs/exp1
```

### See the logs

```bash
agentic-web serve --runs-dir runs                         # http://127.0.0.1:8765
```
```bash
agentic-web export --run-dir runs/exp1 --out exp1.html    # one self-contained file
```
```bash
agentic-logs --runs-dir runs failures                     # for agents and terminals; add --json
```

The console is read-only and cannot move the robot. It has no login, so keep it on the default local address: anyone who
can reach it can read every prompt and image. Agents can start at `/llms.txt`.

Real VLM calls count against the plan of the logged-in Claude account. Each process stops at 150 calls by default.

## Test

No simulator or VLM needed:

```bash
python -m pytest src/bt_executor/test
```
```bash
python -m pytest src/agentic_policy/test
```
```bash
python -m pytest src/agentic_web/test
```

## Reading the results

`vlm_bt` uses skills with built-in checks, while `vlm_only` uses basic moves and judges success itself. The comparison
therefore measures the whole approach, not only the use of a tree. The tree planner's prompt is also strongly guided;
see the [policy README](src/agentic_policy/README.md) for exactly what the VLM is told.

## Third-party material

The YAM model and meshes come from I2RT Robotics under the MIT License, included in `src/yam_description/LICENSE`.
