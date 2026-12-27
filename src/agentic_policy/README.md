# agentic_policy

The agent half of the project: VLM client, perception, behavior-tree planner, recording library, both policies,
experiment runner, report and video. The interfaces are fixed in `docs/CONTRACT.md`.

## Run
```
source scripts/env.sh                       # simulator, skill servers and bt_executor must be running
R="ros2 run agentic_policy"
$R experiment --run-dir runs/exp1 --recordings-dir <same as the skill server> --seed 1 --n-b 3 --n-d 2 --video
$R experiment ... --list                    # what is left
$R report runs/exp1                         # runs/exp1/report/report.md, time.png, vlm.png, episodes.csv
$R record_video out.mp4 --seconds 60        # stand-alone recording
$R measure_localisation --images 3          # real VLM calls, one per image
python -m pytest src/agentic_policy/test    # no simulator, no real VLM calls
```
`experiment` runs one episode per invocation (`--max-episodes` for more), skips finished ones and exits 0; call it again
until nothing is left. Exit code 3 means the simulator, a server or the VLM service failed. Such an attempt is kept as
`episodes/*.infraN`, listed in the report, and run again from the state before it (library and recordings are restored).

Real VLM calls use the login of the installed `claude` CLI and count against that plan. Each process stops at 150 calls
(`--call-cap`). A vlm_only episode can use up to 60, plus retries. Every call is logged in `<run-dir>/vlm/<episode>/`.

## What the VLM is told, and what code does
Read this before comparing the policies.

- **Tree planning.** The prompt has the image, the task facts, the node list and rules from `/bt/describe`, the required
  behaviour (look again, skip failures, replay or else plan and record) and one *syntax* example with made-up nodes.
  It asks which segments are fixed or variable, but says outright that the carry pose is always the same, and the
  executor's node descriptions suggest putting PlaceAt after ReplaySegment in a Fallback. The planner is thus strongly
  guided.
- `/bt/describe` also returns `example_tree` (`bt_executor/trees/clear_table.xml`), a complete hand-written solution. It is **removed** before prompting, because
  the VLM copied it almost word for word when it could see it.
- The tree must pass `/bt/validate` and a check that it does what the plan says. Errors go back to the VLM, 3 tries in all.
  Then the episode fails; there is no fallback tree.
- **vlm_bt perception.** One call per look gives 4 corner pixels for each cube top and for the box rim. Code projects them
  (cube-top plane 0.04 m, rim plane 0.08 m) and turns the grasp by 90 degrees if a finger would land on a neighbouring cube or against the box, or if
  the cube is still there after a try.
  The look that recognises the environment also answers the tree's first LocateObjects, so it is paid for once.
- **vlm_only.** One action per call from image, arm state, full history and its own notes. It gets the same projection,
  the cube, finger and box dimensions, safe heights and a written example cycle. It picks the grasp edge itself.
  `--actions-per-call N` allows several actions per call; that is a different baseline, and the report states the value.
- vlm_bt uses the composite skills (approach, grasp, carry, place_at), vlm_only the primitives (move_to, set_gripper,
  home). The comparison therefore includes the skills' built-in checks, not only the use of a tree.

## Other tasks
`basket.BasketTask` holds the prompts, measurements and grasp rule for LIBERO's basket tasks, for both policies; the policies take it as `task`.
Without it they run the cube task as before. See `src/libero_bridge/README.md`.

## Log files
One try at an episode is an *attempt*. `<run-dir>` holds `episodes/<episode>.json` (result) or `.infraN` (broken off),
`vlm/<episode>/calls.jsonl` (all attempts of an episode, appended), `events/<attempt_id>.jsonl` and `videos/<episode>.mp4`.
All `wall` times are Unix seconds of this machine.

| Field | Where | Meaning |
|---|---|---|
| `attempt_id` | result, `.infraN`, every `calls.jsonl` record, `before_episode/attempt` while running | `<episode>-<UTC start>`. (`attempt` in `calls.jsonl` is something else: the try number within one VLM request.) |
| `episode_wall_start`, `episode_wall_end` | result, `.infraN` | the span of `episode_wall_s`: from the policy's start, after reset, to its end. `null` in `.infraN` if it broke off before that |
| `details.skills[].wall_start`, `.wall_end` | result | from sending the skill goal to its result, planning included. vlm_bt: taken from the executor's events, accurate to its tick; `null` if the leaf refused without calling a skill |
| `video_first_frame_sim_t`, `video_first_frame_wall`, `video_frames`, `video_fps` | result, with `--video` | simulated time stamp and arrival time of the first frame. Position in the file = simulated time - first frame's |
| `bt_events_file` | result, `.infraN` | path below the run directory of the attempt's `/bt/events`, one line per message, written as it arrives; `null` if there were none |

A vlm_only attempt that breaks off keeps its VLM calls, but not its skill times.

## Library
An environment is a box pose plus the number of unexpected objects. Box shift over 15 mm or turn over 10 degrees = new
environment: its recordings are moved out of `recordings_dir`, and a new tree is planned. If the box moves during a run, the
running tree is kept and only the recording is dropped. Going back to a known box position brings its tree and
recordings back. A new tree whose first run fails is discarded, a proven one after two failures in a row.

## Numbers
`total_s` = simulated motion time + VLM wall time + motion-planning wall time. If any skill result lacks its times, the
total is `null` and the report says "not measured". Cost is the list price printed by the CLI, not an amount billed.
Ground truth is read only by `experiment.py`, for the reset and the score.
