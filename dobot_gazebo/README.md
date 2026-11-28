# dobot_gazebo

Simulation of the Dobot Magician (4 DOF + gripper) in **Gazebo Fortress**, moved with the **rqt sliders**
(`rqt_joint_trajectory_controller`) through `ros2_control`. RViz is not opened here: the `visualization_v2` /
`visualization_v3` launch files (package `dobot_visualization_tools_v2`) open their own RViz.

## Setup (once)

```bash
sudo apt update && sudo apt install ros-humble-rqt-joint-trajectory-controller
cd ~/Projects/magician_ros2
colcon build --packages-select dobot_gazebo
source install/setup.bash
```

Without that rqt package the launch file still starts Gazebo and prints the install command above.

## Run

```bash
ros2 launch dobot_gazebo sim.launch.py
```

Two windows open: Gazebo and rqt. In rqt select `/controller_manager` and `arm_controller` (usually selected
automatically), **press the red power button** to enable the sliders, then move them. `speed scaling` sets the speed of
the motion. Closing the Gazebo window stops everything.

If other ROS 2 machines are on the same network (for example somebody else's Gazebo simulation publishing `/clock`),
run `export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1` in every terminal first. `ROS_DOMAIN_ID` does not isolate Gazebo
itself: two `dobot_world` simulations on the same machine are connected through the Gazebo transport (a spawn request can
end up in the other simulation). To run two simulations at once, give each terminal a different `IGN_PARTITION`.

Without rqt, the same command the sliders send can be published by hand:

```bash
ros2 topic pub -w 1 --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l],
    points: [{positions: [0.8, 0.5, 0.3, 1.0, 0.01], time_from_start: {sec: 3}}]}"
```

## Forward-kinematics matrix

A separate launch file from `sim.launch.py`. Start the simulation first, then in another terminal:

```bash
ros2 launch dobot_gazebo fk_matrix.launch.py
```

A small window shows the 4×4 homogeneous matrix `T` from `magician_base_link` to `magician_link_gripper_core`; the
numbers change in real time as the sliders move. Upper-left 3×3 = orientation, right column (bold) = position in metres,
bottom row is always `0 0 0 1`.

The matrix is **computed from the joint angles** (`/joint_states`) with the kinematic chain of the URDF
(`/robot_description`, including the mimic rules), not read from TF. The result matches the TF of
`robot_state_publisher`. Because it only needs those two topics, the GUI also works with the real robot.

The frame can be changed with an argument, for example to see the matrix of the forearm:

```bash
ros2 launch dobot_gazebo fk_matrix.launch.py end_effector_frame:=magician_link_3
```

The origin `magician_base_link` is the one used by `dobot_kinematics` (axis of joint 1, at shoulder height, 0.131 m above
the base plate). The end frame is the gripper flange (`magician_link_gripper_core`, which rotates with joint 4); there is no
offset to the fingertips.

## Sliders

| Joint | Motion | Limits |
|---|---|---|
| `magician_joint_1` | base rotation | ±125° |
| `magician_joint_2` | rear arm | -5° … 90° |
| `magician_joint_3` | forearm | -15° … 70° |
| `magician_joint_4` | end-effector rotation | ±150° |
| `magician_joint_prismatic_l` | gripper opening (m) | 0 … 0.0135 |

The limits come from `dobot_description`. The parallelogram joints (`*_mimic_1`, `*_mimic_2`) and the right gripper jaw
have no slider: they follow their master joint (position = −master).

## Design notes

- **Same geometry as the real robot**: `urdf/magician_gazebo.urdf.xacro` includes
  `dobot_description/model/magician.urdf.xacro` for the link lengths, mesh offsets and joint limits. What is added:
  inertias, collisions, `<ros2_control>` and an anchor to `world`.
- **Mass and inertia are rough estimates** (total ≈ 3.4 kg, inertia = bounding box of each link). Good enough for a
  position-controlled robot, not for dynamics identification.
- **Some joint_2/joint_3 combinations hit the floor** (the gripper hangs about 10 cm below the wrist). That is correct
  physics, not a bug: the joint stops and is held by the contact. A safe example pose: `[0.8, 0.5, 0.3, 1.0, 0.01]`.
- **RViz** (from the visualization launch files) uses the `/joint_states` of Gazebo, so it always equals Gazebo. The Gazebo
  plugin reports the mimic joints as `<name>_mimic`; RViz stays correct because `robot_state_publisher` uses the `<mimic>`
  tags of the URDF.
- The gripper collision uses boxes, not meshes: the visual gripper mesh contains broken submeshes (without normals) that
  make Gazebo crash when used as collision.
- **xacro option `finger_collision:=true`** gives the jaws a finger-pad collision (8 × 9 × 25 mm, friction 1.5) instead of a
  box the size of the whole jaw; it is used by `dobot_hand_teleop` to grasp a cube. The default is `false`: the world 1
  model does not change.
- **Gripper finger that "sticks" at a joint limit (fixed).** A finger that sits exactly on its joint limit (0 or 0.0135 m,
  for example the rqt slider at the end) sometimes does not respond to the next command until another joint moves; this
  applies to either limit. In the initial model 6 of 14 random close/open cycles got stuck, now 16 of 16 work. The fix: the
  robot spawned into Gazebo uses finger limits 1 mm wider (xacro `jaw_physics_margin:=0.001`), while `/robot_description`
  (robot_state_publisher, rqt sliders) stays 0 … 0.0135 m. That is why `sim.launch.py` spawns the robot from the `-string`
  of a second xacro expansion, not from `-topic robot_description`.
- **Arm too slow (fixed).** The Gazebo plugin moves the joints with `velocity = 0.1 × error × update_rate`; at 100 Hz every
  joint behaves like a first-order system with a time constant of about 0.85 s. `config/controllers.yaml` now uses
  `update_rate: 1000` (time constant about 0.12 s, measured on a 0.5 rad step of J2). As a consequence `/joint_states` is
  published at 1 kHz (`ros2 topic hz /joint_states` shows about 1000).
- Position control in the Gazebo plugin is a velocity P-controller (`position_proportional_gain` default 0.1); tracking a
  3-second trajectory converges exactly to the target.
