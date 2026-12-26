# yam_description

I2RT YAM arm (v1) with the linear_4310 gripper: xacro, meshes, SRDF, MoveIt and ros2_control settings.
Source: I2RT's `i2rt` repository, MIT, see `LICENSE`.

`tcp` is the point between the fingertips, 12 mm above their ends. The gripper points along `tcp` +z and opens along `tcp` x.

Changed for simulation:
- **Finger and gripper collision shapes are boxes**, not the original convex pieces. The pads are flat, 26 mm wide. Visual meshes are the originals.
- **Both finger joints are commanded.** The source has joint8 mimic joint7.
- **Grip force is limited** by the joint effort limit: 28 N against 8 N of joint friction, about 20 N net per finger. The real driver caps at 50 N. The friction stands in for the shared motor; without it the two fingers drift sideways together and the cube works loose.
- Arm joint limits, masses and inertias are the source values. Planning speeds in `config/joint_limits.yaml` are below the motor ratings.
