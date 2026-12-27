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

## Variants of LIBERO
Launch arguments `suite`, `env_class` ("module:Class") and `assets`, and the scene keys `bddl`, `init_file` and `env_class`, replace LIBERO's own files.
Every action is one `env.step` at 20 Hz.
