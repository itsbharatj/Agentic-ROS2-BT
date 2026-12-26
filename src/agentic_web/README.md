# agentic_web

Web console, JSON API, digests and command line for the run directories written by `agentic_policy`. Read-only.

```bash
source scripts/env.sh                                   # after: colcon build --packages-select agentic_web
agentic-web serve --runs-dir runs                       # http://127.0.0.1:8765/, updates while a run is going on
agentic-web export --run-dir runs/NAME --out NAME.html  # one self-contained file, 15 MB at most (--max-mb)
agentic-logs --runs-dir runs runs                       # also: episodes, show ID, failures, vlm-calls ID, tail; --json
```

For agents: `/llms.txt` describes the API, ids and rules; `/api/runs/<run>/digest.md` and `/api/episodes/<id>/digest.md` are the
compact summaries. `agentic-logs show ID` prints the same text without a server.

**Times.** Call-to-attempt matching, skill times and the video position come from the fields listed in `agentic_policy/README.md`
("Log files"). Runs logged before those fields existed still work: calls are then matched by count and duration, and vlm_only skills
show only the bounds between two VLM calls. A video position exists for tree events only, because only they carry simulated time.

**Exposing it.** The server listens on 127.0.0.1 and refuses foreign Host names. `--host 0.0.0.0` lets everyone who can reach the
machine read all prompts, answers, images, videos and the live camera: there is no login and no encryption. They cannot change
anything or move the robot. Behind a tunnel or proxy keep 127.0.0.1 and add `--allow-host NAME`. An export contains the prompts and
images too, so treat the file the same way.

**Dependencies.** Python standard library, `agentic_policy` (its `report.py` makes the comparison figures) and OpenCV/NumPy, which
`agentic_policy` needs already. No new packages. `ffmpeg` is used, if present, to shrink videos for the export. `rclpy` is only needed
for the live tree events and cameras; without it the rest works from the files.

**Tests.** `python -m pytest src/agentic_web/test`. `test/make_fake_run.py DIR` writes a FAKE run (test VLM, toy world, invented
times) to try the console on. `node test/screens.js URL OUT_DIR EPISODE_BT EPISODE_ONLY` takes screenshots with Playwright and
checks for script errors, external requests and pages that are too wide.

## Video with the live tree
```
ros2 run agentic_web bt_video runs/exp1 s00_A_vlm_bt out.mp4
```
Puts the state of every tree node beside the recorded camera view, for a vlm_bt episode that was run with `--video`. It is made
from the logs, without simulating again. Needs ffmpeg and the DejaVu fonts. Many red nodes are normal: a Fallback expects its
first child to fail sometimes, and a loop ends when its condition fails.
