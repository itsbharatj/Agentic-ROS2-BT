# libero_bridge

LIBERO's ten `libero_object` tasks ("pick up the X and place it in the basket") behind the same skill interface as the YAM cell.
Both policies and `bt_executor` run unchanged. LIBERO runs as its own process in its own Python; a small Unix socket connects it to ROS.

## Run
LIBERO needs a clone of its repository and a conda environment with robosuite 1.4.0 and mujoco 2.3.7. PyTorch is not needed.
```
export LIBERO_ROOT=<LIBERO clone> LIBERO_CONFIG_PATH=<folder with its config.yaml> LIBERO_PYTHON=<python of that environment>
export MUJOCO_GL=glx LIBGL_ALWAYS_SOFTWARE=1 ROS_DOMAIN_ID=31
source scripts/env.sh
ros2 launch libero_bridge libero.launch.py recordings_dir:=$PWD/runs/libero1_rec                 # terminal 1
ros2 run libero_bridge experiment --run-dir runs/libero1 --recordings-dir runs/libero1_rec \
    --inits 0 --max-episodes 20 --video                                                            # terminal 2
ros2 run libero_bridge summary runs/libero1
```
`--tasks` and `--inits` choose tasks (0-9) and LIBERO's fixed initial states (0-49). State 49 was used for development. The run is resumable.
`ros2 run libero_bridge scripted --init 0` checks the skills with **ground-truth poses**; it is not a policy result.
`experiment --oracle 3` runs the whole chain on answers made from ground truth, for tests only; the report refuses such data.

## What the policies get
- One image with two views: LIBERO's hand camera at the home pose, looking down, and LIBERO's fixed front camera, 720 x 720 pixels each. Both
  cameras are calibrated (the hand camera through the arm's pose), as in the YAM cell. No depth, no simulator state, no success flag.
- **Object height** is measured: the VLM marks the top of an item in both views and code intersects the two viewing rays.
- **Grasp**, one rule for all objects: fingertips 0.03 m below the measured top, but at least 0.01 m above the floor, closing across the narrower side,
  moved or turned if the hand would meet a neighbour. In `vlm_bt` code applies the rule; `vlm_only` is told the rule and applies it itself.
- The size of the basket is known (not its position), like the box in the YAM cell.
- `vlm_bt`: each look is told what the first look of the same run reported. `vlm_only` has its notes and history.

- After a drop, the gripper closes once above the basket. If it meets the item, the drop failed (`place_failed`) and the item is held again. If a look still finds the target at the
  gripper, it is dropped again: by code for `vlm_bt` and `vlm_skills`, by its own moves for `vlm_only`, which is told so.
- `--policies` can add `vlm_skills`: the same skills as the tree, called one at a time by the VLM.

## What a recorded drop means here
Objects differ in height, so the drop uses heights that suit every object up to 0.195 m tall. An object stood on the floor when gripped, so it
hangs below the fingertips by the grasp height, at most 0.165 m. The carry pose is at 0.34 m, where every object clears the 0.14 m rim. The release is
at 0.18 m, where the tallest object still clears the basket floor and the fingers stay above the rim. The recording holds LIBERO's own tool goals at 20 Hz.

There is no motion planner in this cell, so planning time is 0 and a replayed drop takes as long as a planned one.

**LIBERO moves the basket** by up to 41 mm between its initial states, and 51 % of all pairs of states differ by more than the library's 15 mm.
The library then plans a new tree and records again. With perfect vision the ten tasks at state 0 give 4 recordings and 6 replays; after that, the four
stored positions cover all 500 states. `summary` prints how often a drop was really replayed.

## Reading the results
- LIBERO's `check_success` looks only at the target. A run that also puts a wrong item into the basket passes. `summary` counts that separately.
- Success is checked at the end of the episode, not at every step, and LIBERO's usual limit of 280 steps is not enforced; `summary` prints the steps.
- Simulated time stands still while the VLM thinks.
- The arm moves to the home pose before the episode starts, for both policies.
- In every task the target stands at one of only two places (within about 1 cm). The policies are not told.

## LIBERO-Pro 2.0
Its runtime disturbances D01 to D20 of `libero_object`, in its own simulator. What each one does here, and the proposed protocol: [LIBERO_PRO.md](../../docs/LIBERO_PRO.md).

Set-up, once, from its `evaluation.zip` and `assets.zip`, below `.deps/libero_pro`:
- `simulator/`: its `simulator-source`, with the asset folder copied to `simulator/libero/libero/assets`
- `bddl_libero_object/`: `service-source/assets/bddl/libero-pro2.0-1680-v1/libero_object`
- `cfg/config.yaml`: LIBERO's path file, pointing into `simulator/libero/libero`
- a conda environment `libero-pro` with Python 3.8, mujoco 3.2.3, robosuite 1.4.0, numpy 1.22.4, bddl 1.0.1, future, jupytext, networkx, numba, scipy, opencv, easydict, gym, cloudpickle, matplotlib

```
source scripts/libero_pro_env.sh
ros2 run libero_bridge pro_check --cases D01 D02 --tasks 1 8 --init 11      # ground-truth poses, no VLM, no ROS servers needed
ros2 launch libero_bridge libero.launch.py recordings_dir:=$PWD/runs/pro1_rec                # terminal 1
ros2 run libero_bridge experiment --run-dir runs/pro1 --recordings-dir runs/pro1_rec --cases D02 --tasks 1 --inits 48 \
    --policies vlm_bt vlm_skills vlm_only --max-episodes 3 --video                                                     # terminal 2
```
- The disturbance is armed when the policy starts: after 10 settling steps and the move to the home pose.
- Images, robot state and the instruction reach the skills and the policies through its observation filter, rendered at every step. No policy is told about a disturbance; only the scorer's ground truth holds its log.
- Camera calibration is the one from before the disturbance.

## Variants of LIBERO
Launch arguments `suite`, `env_class` ("module:Class") and `assets`, and the scene keys `bddl`, `init_file` and `env_class`, replace LIBERO's own files.
Every action is one `env.step` at 20 Hz.
