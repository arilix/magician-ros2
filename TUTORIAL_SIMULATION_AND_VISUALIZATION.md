# Tutorial: Dobot Magician simulation + visualization v2 and v3

Three things are run, each in its own terminal:

| Terminal | Command | Purpose |
|---|---|---|
| 1 | `ros2 launch dobot_gazebo sim.launch.py` | Simulation: Gazebo + rqt (sliders to move the robot). No RViz |
| 2 | `ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py` | FK monitor + reachable region of the **flange** |
| 3 (or instead of 2) | `ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py` | FK monitor + reachable region of the **gripper fingertip**, cut at the table |

RViz is opened by the visualization launch files (v2 and v3), not by the simulation. The order: simulation first, then
visualization. The visualization only reads topics (`/joint_states`, `/robot_description`) and never sends commands to the
robot, so it is safe to start at any time once the simulation is up.

![FK monitor](docs/images/fk_monitor.png)

*The FK monitor of visualization v3 (screenshot with a simulated robot).*

---

## 1. Setup (once)

```bash
sudo apt update
sudo apt install ros-humble-rqt-joint-trajectory-controller python3-opengl python3-pyqt5

cd ~/Projects/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2
```

* The warning `Unknown distribution option: 'tests_require'` during the build is harmless.
* If `dobot_description` has never been built, add its name to `--packages-select`.
* Rebuild `dobot_visualization_tools_v2` every time its code changes.

## 2. In every new terminal

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/magician_ros2/install/setup.bash
```

If other ROS 2 machines are on the same network (for example somebody else's Gazebo simulation), isolate first. The values
**must be the same in all terminals** you use for the simulation and the visualization:

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
```

---

## 3. Terminal 1: the simulation

```bash
ros2 launch dobot_gazebo sim.launch.py
```

Two windows open within about 10–20 seconds: **Gazebo** and **rqt** (sliders). RViz is not opened here.

1. In rqt select `/controller_manager` and `arm_controller` (usually selected automatically).
2. **Press the red power button** in rqt. The sliders are only active after that.
3. Move the sliders. `speed scaling` sets the speed of the motion.

| Slider | Motion | Limits |
|---|---|---|
| `magician_joint_1` | base rotation | ±125° |
| `magician_joint_2` | rear arm | −5° … 90° |
| `magician_joint_3` | forearm | −15° … 70° |
| `magician_joint_4` | end-effector rotation | ±150° |
| `magician_joint_prismatic_l` | gripper opening | 0 … 0.0135 m |

Check that the simulation is healthy (another terminal):

```bash
ros2 control list_controllers      # joint_state_broadcaster and arm_controller must be "active"
ros2 topic hz /joint_states        # about 1000 Hz (1 kHz controller manager)
```

> Some J2/J3 combinations make the gripper hit the table. That is correct physics: the joint stops and is held by the contact.

**Stop:** close the Gazebo window, or `Ctrl+C` in terminal 1.

---

## 4. Terminal 2: visualization v2 (TCP = flange)

```bash
ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py
```

**Two windows** open: the monitor "Dobot Magician · Forward Kinematics" and RViz showing the robot and a **transparent green
region**. Without `use_sim_time:=true` RViz also works well with the simulation; add that option if you see TF warnings.

![RViz with the reachable region](docs/images/rviz_reachable_region.png)

Options:

| Option | Default | Meaning |
|---|---|---|
| `rviz:=false` | `true` | do not open a new RViz |
| `region:=false` | `true` | do not publish the reachable region |
| `use_sim_time:=true` | `false` | RViz follows the Gazebo `/clock` |
| `joint_topic:=dobot_joint_states` | `joint_states` | another joint topic (absolute J3 convention, see the parameter panel) |
| `tcp_topic:=...` | `dobot_TCP` | TCP from the real robot driver (for the cross-check) |

### How to read the monitor

* **Joints**: the angle of each joint, the difference from the reference, the speed, a position-within-limits bar.
* **TCP position**: X, Y, Z, r in mm and degrees.
* **Homogeneous transformation matrix**: `T = Rz(J1)·Tx(ρ)·Tz(z)·Rz(J4)`, the fourth column is the position (mm).
* **Forward-kinematics formulas**: the formulas with live numbers. **Orange** numbers have just changed (they fade in about 1 s).
* **Cross-check**: the difference of the model against the URDF chain (always present) and against `/dobot_TCP` (real robot
  only; in the simulation it says "no data").
* **Side view / Top view**: the robot drawn from the real URDF meshes, with angle arcs, the TCP and the TCP trail.
* **Freeze** holds all numbers. **Set reference** makes the "Δ from reference" columns count from now.
* **Parameters & connection**: arm lengths, TCP offset, J3 mode, joint units, topics. Click *Apply topics* after changing a
  topic.

In v2 the TCP is the **gripper flange** (no fingertip offset), and the green region is the reach of the flange. The region is
only shown in RViz, not in the monitor.

**Stop:** `Ctrl+C` in terminal 2. Closing only the monitor window does not stop the other nodes of that launch.

---

## 5. Terminal 3: visualization v3 (TCP = fingertip, region cut at the table)

```bash
ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py
```

The options are the same as for v2, plus `ground_margin:=<mm>` (safety distance above the table, default 0).

Differences from v2:

| | v2 | v3 |
|---|---|---|
| TCP in the monitor | gripper flange | **fingertip**, 104.8 mm below the flange (measured from the URDF meshes) |
| `dz` in the parameter panel | 0.00 mm | −104.80 mm |
| Green region | reach of the flange | reach of the **fingertip**, **cut at the table plane** (z ≥ −131.3 mm) |
| Region in the monitor | none | yes: the ρ–z slice (side view) and the footprint from above (top view) |
| Region topic | `/dobot_reachable_region` | `/dobot_reachable_region_v3` |

The check box **Show reachable region** (parameter panel) hides the region in the monitor. The v3 region does not take the
base column into account: only the table plane is.

**v2 and v3 can run at the same time**: the node names, the region topics and the RViz configurations differ. Start v3 in
terminal 3 while v2 runs in terminal 2 (tested side by side against the same simulation). Each opens its own RViz, so there
will be two RViz windows; use `rviz:=false` on one of them if one is enough.

**Stop:** `Ctrl+C` in its terminal.

---

## 6. Exercise: move the robot and compare

Besides the sliders, the robot can be moved from a terminal (any terminal that has been sourced):

```bash
ros2 topic pub -w 1 --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l],
    points: [{positions: [0.8, 0.5, 0.3, 1.0, 0.01], time_from_start: {sec: 3}}]}"
```

Replace `positions: [J1, J2, J3, J4, gripper]` (radians, gripper in metres) with the poses below. Reference numbers in the
monitor once the robot has stopped:

| Pose `[J1, J2, J3, J4, gripper]` | v2 (flange) | v3 (fingertip) |
|---|---|---|
| `[0.8, 0.5, 0.3, 1.0, 0.01]` safe, far above the table | X 158.25 · Y 162.94 · **Z +13.02** · r 103.13 | same X and Y · **Z −91.78** |
| `[0.5, 0.8, 0.09, 0.3, 0.0]` fingertip just above the table | **Z −20.17** | **Z ≈ −125** (table at −131.3) |
| `[0.0, 0.9, 0.46, 0.0, 0.0]` asked far below the table | the robot stops at the table | the fingertip stops at **Z ≈ −131** |

The third pose shows why v3 cuts the region: the robot cannot go through the table, and in the simulation the fingertip stops
exactly at the plane where the green region is cut (measured −131.1 mm against the plane at −131.3 mm).

Other things to try:

* Move J1 slowly and watch the orange TCP trail in the top view. *Clear trail* removes it.
* Click **Freeze**, move the robot (the numbers stay), then click again (Resume).
* Click **Set reference**, then move the robot: the Δ and speed columns count from that point.
* Open/close the gripper with the slider `magician_joint_prismatic_l`: the height of the fingertip does not change, so the
  region does not change.

---

## 7. Using your own RViz

The simulation does not open RViz. If you prefer an RViz that you opened yourself (or that is already open), run the
visualization with `rviz:=false`, then in your RViz: **Add → By topic → choose `/dobot_reachable_region` (v2) or
`/dobot_reachable_region_v3` (v3) → Marker**, and set the *Durability Policy* to *Transient Local*. Also add a *RobotModel*
display (Description Topic `/robot_description`) and set the *Fixed Frame* to `magician_root_link`.

---

## 8. Common problems

| Symptom | Cause and solution |
|---|---|
| Monitor badge "NO DATA" | The simulation is not running, or `ROS_DOMAIN_ID` / `ROS_LOCALHOST_ONLY` differ between terminals. Check `ros2 topic hz /joint_states` in the same terminal. |
| Side/top view says "Loading robot model" or the robot is not drawn | `/robot_description` has not been received. Make sure the simulation (robot_state_publisher) runs, then wait a few seconds. |
| The green region does not appear in RViz | Use the right topic (v2: `/dobot_reachable_region`, v3: `/dobot_reachable_region_v3`) with Durability *Transient Local*. Check `ros2 topic info <topic>`. |
| rqt sliders are grey | The red power button has not been pressed, or `arm_controller` is not active (`ros2 control list_controllers`). |
| rqt does not appear, an apt message in the terminal | `sudo apt update && sudo apt install ros-humble-rqt-joint-trajectory-controller` |
| OpenGL error / `ModuleNotFoundError: OpenGL` or PyQt5 | `sudo apt install python3-opengl python3-pyqt5` |
| The robot does not reach the requested pose | The gripper probably hits the table. Try another pose (see the exercise). |
| The button *Align TCP offset to driver* is grey | Normal in the simulation: there is no `/dobot_TCP`, only the real robot publishes it. |
| The "FK − URDF" row of the cross-check is orange after *Align* | Expected: you made the TCP of the model equal to the driver definition, not a point on the URDF. |
| Two simulations on one machine disturb each other | `ROS_DOMAIN_ID` does not separate Gazebo. Use a different `IGN_PARTITION` in each terminal. |
| A code change is not visible | `colcon build --packages-select dobot_visualization_tools_v2`, then `source install/setup.bash` again. |

---

## 9. Hand-pose teleoperation (optional)

The package `dobot_hand_teleop` moves the simulated robot with your hand (MediaPipe + webcam) in a second world with a 20 mm
cube; see [dobot_hand_teleop/README.md](dobot_hand_teleop/README.md).

```bash
cd ~/Projects/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2 dobot_hand_teleop   # once, or after changes
source install/setup.bash
ros2 launch dobot_hand_teleop hand_teleop.launch.py
```

---

## 10. Command summary

```bash
# every terminal
source /opt/ros/humble/setup.bash && source ~/Projects/magician_ros2/install/setup.bash

# terminal 1
ros2 launch dobot_gazebo sim.launch.py

# terminal 2
ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py

# terminal 3
ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py

# checks
ros2 control list_controllers
ros2 topic hz /joint_states
ros2 topic info /dobot_reachable_region_v3
```

For the real robot the visualization commands are the same, and the simulation is replaced by the bringup of the real robot
with rqt sliders: see [dobot_real_control/README.md](dobot_real_control/README.md). Technical documentation of the packages is
in `dobot_visualization_tools_v2/README.md` and `dobot_gazebo/README.md`.
