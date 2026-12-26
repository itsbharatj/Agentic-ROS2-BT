# yam_sim

The Gazebo Sim cell: world, launch files, camera bridge, scene reset and ground truth.

```
src/yam_sim/scripts/install_abseil_compat.sh      # once per checkout
ros2 launch yam_sim cell.launch.py recordings_dir:=/path/to/recordings scene_cam:=true
```

The install script is needed because the conda build of gz_ros2_control wants an older libabseil than the `yam` env has. It goes in `.deps/abseil`; only the Gazebo process sees it.

**Overhead image:** up = world +x, right = world -y. For a point at height `z`:
`x = 0.32 - (v - cy) (1 - z) / fy`, `y = 0.03 - (u - cx) (1 - z) / fx`, with fx, fy, cx, cy from `/overhead/camera_info`.

**Reset:** cubes missing from `scene_json` are parked behind the robot base. Send the arm home first.

**Ground truth:** `in_box` needs the cube centre between the walls and 0.015 <= z < 0.08.

**Physics settings that matter for grasping** (`worlds/yam_cell.sdf`): 1 ms steps and the Bullet collision detector. With 2 ms steps and the default detector, cubes slipped out during fast moves. Grasps hold by friction only.

The box floor has a low wedge, because all drops go to the same spot and cubes stack above the rim on a flat floor.
