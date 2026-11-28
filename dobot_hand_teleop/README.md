# dobot_hand_teleop

Control the Dobot Magician with hand pose (MediaPipe + webcam) in the Gazebo **world 2**, which contains a **20 mm cube** the
gripper can grasp. The thumb and the index finger act as the gripper. The display is the same as `visualization_v3` (FK
monitor with TCP = fingertip, green reachable region in RViz and in the monitor).

```bash
cd ~/Projects/magician_ros2
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2 dobot_hand_teleop
source install/setup.bash
ros2 launch dobot_hand_teleop hand_teleop.launch.py
```

Four windows open: **Gazebo** (world 2), the FK **monitor**, **RViz**, and the **camera preview** ("Dobot hand teleop").

## How to use it

1. Sit about 50–60 cm from the webcam with enough light. Palm towards the camera, fingers up.
2. Hold the hand in a comfortable position, then press **`c`** in the preview window: the white box (the "control box") moves
   to your hand. The size of the hand at that moment becomes the "neutral distance".
3. Move the palm inside the box:

   | Hand motion | Robot motion (frame `magician_base_link`) |
   |---|---|
   | right / left | gripper tip to the right / left in the Gazebo view (−y / +y) |
   | up / down | gripper tip up / down (4 mm … 100 mm above the table) |
   | towards / away from the camera | gripper forward / backward (x = 0.14 … 0.26 m) |
   | rotating the hand (roll) | gripper rotates (J4, tool yaw ±90°) |
   | **thumb and index finger brought together** | gripper closes; fingers apart: gripper opens |

   The Gazebo camera in world 2 is behind and beside the robot and looks forward (+x), so the right of the screen is roughly
   −y: hand to the right = gripper to the right on the screen.
4. Keys in the preview: **`c`** centre the box on the hand, **space** pause/resume, **`q`** quit.
5. Hand not detected for more than 0.4 s: the robot **holds its pose**. When the hand comes back the robot continues from its
   present pose (no jump).

### Grasping the cube

The cube is at (x = 0.20 m, y = 0) on the ground, exactly in the middle of the work box (hand in the middle of the box,
`nx = nz = 0`).

1. Spread the thumb and index finger (gripper fully open) and move the hand until the gripper tip is right above the cube.
2. Lower the hand until the gripper tip almost touches the ground (automatic lower limit: 4 mm above the table).
3. Bring the thumb and index finger together: the gripper grasps (the finger joint stops at about 9.4 mm; the cube is 20 mm
   wide).
4. Lift and move the hand; spread the fingers to release.

How precise must you be? Measured in simulation: the gap between the finger pads when open is 27 mm, so the 20 mm cube is
still grasped when the gripper tip is off by **±3 mm** sideways (in the opening/closing direction of the fingers); **4 mm** is
already a miss. A cube tilted by up to **20°** relative to the gripper is still grasped (the fingers turn it straight).
Rotating the hand helps when the cube is not aligned. One pixel in the preview is about 0.7 mm at the robot (sideways), so
move the hand slowly near the cube.

## Parts

```
webcam ─> hand_tracker (MediaPipe)  ─ hand/pose, hand/pinch ─>  teleop_controller ─ /arm_controller/joint_trajectory ─> Gazebo
           preview window, control box                           IK, region limits, smoothing                         world 2
                                                                 teleop/tip_target (debug)        visualization_v3 reads /joint_states
```

* `worlds/dobot_world2.sdf`: world 2 = world 1 + `grasp_cube` (20 mm, 20 g, friction 1.5) + a GUI camera behind the robot.
* `launch/sim_world2.launch.py`: Gazebo world 2, the robot with **finger pads** (`finger_collision:=true` in the
  `dobot_gazebo` xacro), controllers. Option `headless:=true` for no Gazebo window.
* `launch/hand_teleop.launch.py`: everything (the above + `visualization_v3` + controller + tracker).
* `hand_tracker.py` (runs in the MediaPipe venv), `teleop_controller.py` (runs in the normal ROS Python).
* Pure logic, covered by tests: `hand_features.py` (landmarks → position/size/roll/pinch), `ik.py` (closed-form IK +
  reachable region), `teleop_logic.py` (mapping, limits, smoothing, gripper).

The controller computes the IK for the **gripper tip** (104.8 mm below the flange, measured from the URDF meshes) and limits
its target to the same reachable region that `visualization_v3` shows (URDF joint limits, cut at the table + 4 mm). A target
outside the region is replaced by the nearest point on its edge. The gripper tip moves towards the target at a maximum of
0.3 m/s.

## MediaPipe setup

MediaPipe and OpenCV live in a separate venv so that the `numpy`/`opencv` of other workspaces are not disturbed:

```bash
virtualenv --python /usr/bin/python3 ~/python_env/dobot_handpose        # python3-venv may be missing, virtualenv works
~/python_env/dobot_handpose/bin/pip install numpy==1.26.4 opencv-python==4.9.0.80 "protobuf>=4.25.3,<5" \
    absl-py attrs flatbuffers matplotlib
~/python_env/dobot_handpose/bin/pip install --no-deps mediapipe==0.10.21
```

Version 0.10.21 was chosen because it still has the `mp.solutions.hands` API with the hand model inside the wheel (no model
download). The warning "mediapipe requires sounddevice" is harmless. The venv takes about 410 MB. The launch file uses that
venv's Python for the tracker (`python:=...` to change it); `rclpy` stays visible through the `PYTHONPATH` of
`source install/setup.bash`.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `camera:=1` | `0` | `/dev/video<N>` |
| `python:=...` | `~/python_env/dobot_handpose/bin/python` | Python with mediapipe and opencv |
| `preview:=false` | `true` | no preview window |
| `headless:=true` | `false` | Gazebo without a window |
| `rviz:=false` / `region:=false` | `true` | no RViz / no reachable region in RViz |
| `use_sim_time:=true` | `false` | RViz follows `/clock` |
| `ground_margin:=...` | `4.0` | mm of the gripper tip above the table (also cuts the reachable region) |

Other parameters (work box size, speed, pinch thresholds, smoothing) are in `config/teleop.yaml` with comments.
The pinch thresholds appear twice (the tracker only uses them to draw the gripper state, the controller to command); keep
the values equal.

If the gripper does not close fully when you pinch, raise `pinch_closed`; if it does not open fully, lower `pinch_open`.
If the hand motion feels too coarse, raise `smoothing_time`; too sluggish, lower it.

## What was measured and fixed along the way

* **Gripper fingers.** The original simulation collision is a box the size of the whole jaw (up to 56 mm sideways) and the two
  boxes overlap. For grasping, **finger-pad** collisions were made (8 × 9 × 25 mm, inner surface at ±0.6 mm) with friction
  1.5, active only with `finger_collision:=true` (world 1 does not change).
* **Fingers "sticking" at a limit.** A finger exactly at its joint limit (whatever the value) sometimes does not respond to the
  next command until another joint moves (depending on the direction of the last J4/J1 motion; it also happens without finger
  collisions and in world 1). The robot spawned into Gazebo uses finger limits 1 mm wider (`jaw_physics_margin` in the
  `dobot_gazebo` xacro, used by `sim.launch.py` and `sim_world2.launch.py`): 16 of 16 close/open cycles with commands of
  exactly 0 and 13.5 mm worked. The teleop gripper command is also kept 0.5 mm away from the limits (0.5 … 13.0 mm) as a
  second layer.
* **Sluggish arm.** The Gazebo plugin moves the joints with `velocity = 0.1 × error × update_rate`; with a 100 Hz controller
  manager the arm lags the target with a time constant of about 0.85 s. `dobot_gazebo/config/controllers.yaml` now uses
  `update_rate: 1000` (about 0.12 s, no overshoot), for world 1 and world 2. As a consequence `/joint_states` is published at
  1 kHz.
* **Monitor CPU load.** At 1 kHz the monitor used 400% CPU (a ROS pump loop calling an empty `spin_once` of 151 µs 20 times
  per 2 ms, plus spinning OpenBLAS threads). Now the ROS executor runs in its own thread, messages are received raw and only
  about 100 Hz are decoded, `OPENBLAS_NUM_THREADS=1`, and the GL view is redrawn only when its data changes: about 45% at
  rest.

## Tests

```bash
cd ~/Projects/magician_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m pytest dobot_hand_teleop/test dobot_visualization_tools_v2/test -q
```

The tests cover the hand features from synthetic landmarks, IK (including the gripper tip on the official URDF chain), the
teleop mapping (direction, joint limits, table, speed, gripper, yaw), and the monitor logic.

Tested in simulation (headless and with windows) with a synthetic hand publishing `hand/pose` and `hand/pinch`: descend to
the cube, grasp, lift 72 mm, move 60 mm, descend, release; the cube lands at (200 ; −60 ; 10) mm and the gripper tip follows
the target to 0.1 mm at rest.

**Not tested with a real hand**: the quality of the MediaPipe tracking on your hand, the comfort of the mapping, and the pinch
thresholds that suit you could not be measured. The camera was only opened to check that it can be read and that the process
runs; no camera image was saved or viewed. The thresholds and the box size in `config/teleop.yaml` are a starting point that
needs tuning.
