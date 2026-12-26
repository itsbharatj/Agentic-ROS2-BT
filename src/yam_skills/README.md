# yam_skills

The `/skills/*` action servers (interface: `docs/CONTRACT.md`). MoveIt 2 plans: Pilz PTP, then RRTConnect if that is blocked; vertical moves are Cartesian.

- `sim_duration` is simulation time without planning. `plan_wall_s` is wall time.
- "Gripper open" is 0.075 m, which clears a cube 0.09 m away.
- `grasp` opens and lifts again after a miss. Any skill that ends in `dropped` opens the gripper.
- `place_at` from the carry pose with target z >= 0.08 moves the planner's box to the target. From anywhere else it is a put-back: the box stays and nothing is recorded.
- `replay` reads the file each time and checks joint and speed limits.

Check with known poses, while `cell.launch.py` runs: `src/yam_skills/scripts/smoke.py --seeds 1 2`
