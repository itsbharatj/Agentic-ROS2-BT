# Interface contract

One YAM arm (6 joints + linear_4310 parallel gripper) in an enclosure clears 4 cubes from a table into an open box.
Two policies are compared: **vlm_only** (the VLM chooses every motion) and **vlm_bt** (the VLM writes a behavior tree;
fixed segments are recorded on first use and replayed later).

## Rules
- Neither policy may read simulator ground truth. Only the scorer and scene reset may.
- Nothing may fake a grasp (no detachable joints, no attaching). Grasps hold by contact friction.
- Never report an invented number. If something is flaky, say so.

## World (metres, frame `world`)
- `world` = robot base frame, table top is z=0, base bolted at the origin, x forward, y left.
- Cubes: 0.04 side, names cube_red, cube_green, cube_blue, cube_yellow. Default region x 0.24..0.39, y -0.24..0.08, any yaw, centres >= 0.09 apart.
  (Was 0.44: `approach` is 0.10 above the cube, and beyond x = 0.39 the far corner is out of reach there with the gripper straight down.)
- Box: model `box`, open top, inner 0.18 x 0.18, wall height 0.08, default centre (0.30, 0.27). Static but movable by reset.
  The floor has a low wedge (ridge along the box's x axis, 0.034 high): the drop is replayed at one spot, and on a flat floor the cubes stack above the rim.
  Release height 0.12. At that height box centres up to about 0.45 m from the base work: checked (0.30, 0.27), (0.38, 0.24), (0.36, 0.23), (0.20, 0.32); (0.40, 0.24) is out of reach.
- Enclosure: static table, four corner posts, top frame, low-opacity or thin walls that do not block the camera or arm.
- Overhead camera at (0.32, 0.03, 1.0) looking straight down, 960x720 RGB, 5 Hz, wide enough to see all cubes, the box and the base edge.
  Image up = world +x, image right = world -y. Horizontal field of view 0.90 m at z=0; fx = fy = 1066.7, cx = 480, cy = 360.
- Second camera `scene_cam` (640x480, 10 Hz, angled view) for videos only.
- World name `yam_cell`. Gazebo Sim 8 (Harmonic), server only, `-r`.

## ROS packages (src/)
| Package | Owner | Content |
|---|---|---|
| agentic_bt_interfaces | BT | actions, services, messages below (ament_cmake) |
| yam_description | SIM | URDF/xacro, meshes, SRDF, MoveIt config, ros2_controllers |
| yam_sim | SIM | world, launch, camera bridge, scene reset, ground truth |
| yam_skills | SIM | skill action servers (MoveIt 2) |
| bt_executor | BT | BehaviorTree.CPP v4 (C++) runner |
| agentic_policy | AGENT | VLM client, planner, recording library, both policies, experiment runner, report |

## Topics and services
- `/overhead/image`, `/overhead/camera_info`, `/scene_cam/image`, `/joint_states`, `/clock`
- `/sim/reset` (ResetScene): `scene_json` = {"cubes":{"cube_red":[x,y,yaw],...},"box":[x,y,yaw]} -> success, message. Also stills velocities. The arm is sent home separately with the `home` skill.
- `/sim/ground_truth` (GetGroundTruth): -> `state_json` {"cubes":{name:[x,y,z]},"box":[x,y,yaw],"in_box":[names]} (scorer only)

## Skills: one action server each, `/skills/<name>`, all of type `Skill`
Goal: `geometry_msgs/Pose target`, `float64 value`, `string recording`, `string record_as`
Result: `bool success`, `string failure_code`, `string message`, `float64 sim_duration`, `float64 plan_wall_s`, `float64 gripper_width`
Target orientation: only yaw is used; the gripper always points straight down. Target position = point between the fingertips.
| name | uses | does |
|---|---|---|
| home | | arm to home, clear of the overhead view of cubes and box; gripper open |
| approach | target | collision-aware move to 0.10 above target.z, gripper open |
| grasp | target | straight down to target, close; success if width shows a cube is held |
| carry | | lift straight up, then go to the single fixed carry pose; fails `dropped` if the cube is lost |
| place_at | target, record_as | from the carry pose: move above target, release, return to carry pose. target.z = release height. If record_as is set, save the whole executed segment |
| replay | recording | play a saved segment. Refuses with `bad_start` if the arm is not near the segment's first joint state |
| move_to | target | plain move of fingertips to target (used by vlm_only) |
| set_gripper | value | opening in metres, 0..0.09 (used by vlm_only) |
failure_code: "" | no_plan | missed_grasp | dropped | place_failed | bad_start | no_recording | timeout | aborted
Recordings: `<recordings_dir>/<name>.json`: {name, joints[], gripper[], times[], created, env_signature}. Skill-server parameter `recordings_dir`.
Every skill enforces workspace, joint and speed limits. Skills are serialised: only one runs at a time.

## BT executor
- Action `/bt/execute` (ExecuteTree): goal `tree_xml`, `context_json` -> `success`, `failure_code`, `events_json`; feedback `node`, `status`.
- Service `/bt/validate` (ValidateTree): `tree_xml` -> `valid`, `errors[]`. Unknown nodes, missing ports and unparsable XML are errors.
- Service `/bt/describe` (DescribeNodes): -> `nodes_json`, the node list and ports, given to the VLM.
- `/bt/events` (std_msgs/String JSON lines: t, node, name, from, to).
- Leaf nodes: LocateObjects, HasNextCube, NextCube, Home, Approach, Grasp, Carry, PlaceAt, ReplaySegment, MarkDone, RecordFailure.
  LocateObjects calls `/agent/locate` (Locate: -> success, `objects_json`) and fills the cube queue and box pose on the blackboard.
  Skill leaves map 1:1 onto `/skills/*`. Standard BT.CPP control and decorator nodes are allowed.
- Typical tree:
  loop until LocateObjects finds no cubes: for each cube: Approach, Grasp, Carry, Fallback(ReplaySegment name=drop, PlaceAt record_as=drop), MarkDone.
  A failed cube is recorded and skipped, then found again by the next LocateObjects.

## agentic_policy
- VLM client runs `claude -p` headless (existing Claude Code login; never touch credential files), model claude-opus-5-6, image input, `--json-schema`,
  `--tools ""`, `--strict-mcp-config`, `--no-session-persistence`. Logs every call: prompt, image path, output, latency, tokens, listed cost. Hard cap on calls per process.
- The VLM returns pixels; code projects them to the table plane or cube-top plane using camera_info. The same projection serves both policies.
- vlm_bt first run in a new environment: the VLM gets the image and node list, says which segments are fixed and which vary, and writes the tree XML;
  it is validated and errors are sent back (max 3 tries). Tree + recordings + environment signature (box pose) are stored in a library.
  Later runs: the stored tree is reused; LocateObjects makes one VLM call per look. If the box moved > 0.015 m or the VLM sees a new layout, drop the recording and calibrate again.
- vlm_only: each step the VLM gets the current image, arm state, step history, and picks one of move_to / set_gripper / home / done. Pixel target + height + yaw.
- Metrics per episode: cubes in box (ground truth, scorer), motion_sim_s, vlm_wall_s, plan_wall_s, total_s = sum of the three, VLM calls, tokens, cost, retries, failure codes.

## Clarifications (v2, binding)
1. `Locate.objects_json` = {"cubes":[{"name","x","y","z","yaw"}],"box":{"x","y","z":0.0,"yaw"},"in_box":[names]}. Only cubes still on the table are in "cubes"; z is the grasp height (cube centre, 0.02). success=false when the VLM fails or no box is seen. The box release height is set by the tree (about 0.12).
2. When a skill leaf finishes, its entry in `events_json` and `/bt/events` also carries "skill", "success", "failure_code", "sim_duration", "plan_wall_s" (from the Skill result) and "cube" if known.
3. SIM publishes TF `world`->`tcp` (point between the fingertips). Overhead image: up = world +x, right = world -y.
4. At target yaw=0 the fingers open and close along world y; positive yaw is counter-clockwise seen from above. Skills must keep the requested yaw modulo 180 degrees (never 90): the policies choose the finger axis to avoid neighbouring cubes.
5. `recordings_dir` is a plain shared-disk path given at launch. The skill server reads the file at each replay (no caching), because agentic_policy moves recordings in and out when the environment changes. It creates the directory if missing and writes files atomically.

## Web console (package agentic_web, owner WEB)
Reads run directories written by agentic_policy; read-only, no robot control. Works live during a run and on finished runs, with or without ROS running.
Run directory: manifest.json, episodes/<id>.json (result), episodes/<id>.infraN (not counted, must be shown as such), vlm/<id>/calls.jsonl + images/, library/, videos/<id>.mp4, report/.
Every view has a machine-readable equivalent, so agents and people read the same facts.

## LIBERO cell (package libero_bridge)
Same skills, action type, result fields and executor services. Differences: world = LIBERO's world frame (floor z = 0, robot base at x = -0.6); `home` is also the
pose from which the hand camera looks at the scene; `/overhead/image` is that hand camera and `/front/image` the fixed one, both taken on request (`/sim/look`);
simulated time advances only with robot actions; `/sim/reset` takes {"task", "init"}; `in_box` follows LIBERO's check_success. "cubes" holds the one target.
