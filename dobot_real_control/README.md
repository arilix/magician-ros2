# dobot_real_control

Move the **real Dobot Magician (USB)** with the position sliders of `rqt_joint_trajectory_controller`, displayed with
`visualization_v3` (FK monitor, TCP = gripper tip, green reachable region) and RViz.

There is a **safety mode** so that no servo, the base above all, is driven into its mechanical stop (which can strip a
gear), and a **gripper slider** (open/close) in the same rqt window.

| rqt sliders (J1–J4 + gripper) | RViz with the reachable region |
|---|---|
| ![rqt sliders](../docs/images/rqt_sliders.png) | ![RViz](../docs/images/rviz_reachable_region.png) |

![FK monitor](../docs/images/fk_monitor.png)

*The screenshots were taken with a simulated robot (`test/fake_dobot.py`, see [Tests](#tests)), so nothing moved. rqt is in
monitor mode (greyed sliders, red power button): press the power button to enable the sliders. Note that the slider ranges are
the safe ranges, not the ranges of the stack.*

`rqt_joint_trajectory_controller` only talks to a ros2_control controller. The real stack has none, so the node
`arm_bridge` plays a fake controller for rqt and translates the sliders into `/PTP_action` goals (MOVJ_ANGLE) for the real
stack, with additional protection.

```
rqt sliders ─ /arm_controller/joint_trajectory ─> arm_bridge ─ /PTP_action (MOVJ_ANGLE, degrees) ─> PTP server ─> robot
rqt         <─ /arm_controller/controller_state ─ arm_bridge <──────── /joint_states (real robot, 20 Hz)
visualization_v3 + RViz  <──── /joint_states ──────────────────────────────────────────────────────────── robot
```

## Run

In **every** terminal used for this robot (other computers on the LAN could otherwise publish
`/arm_controller/joint_trajectory` and move the robot; the launch file refuses to start without `ROS_LOCALHOST_ONLY=1`):

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
cd ~/Projects/magician_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
colcon build --packages-select dobot_real_control          # once
ros2 launch dobot_real_control real_robot_sliders.launch.py            # read only: the robot does NOT move
ros2 launch dobot_real_control real_robot_sliders.launch.py motion:=true   # motion allowed (see "Which sliders are followed")
```

Three windows open: **rqt** (sliders), **RViz** and the **FK monitor**. Always clear the work area of the arm first.

### Safe sequence (first motion)

1. Do not drag the arm by hand (unlock button) while the motion is on. Release the button and the arm locks again.
2. The arm pose must be inside the joint ranges (not the folded pose after power-up). If it is not, run the homing service
   (the arm moves to the position 150, 0, 100 mm):
   `ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure`
3. With `motion:=false` (the default), switch the motion on:
   `ros2 service call /arm_bridge/enable std_srvs/srv/SetBool "{data: true}"`.
   The service refuses when there are alarms, when the pose is outside the ranges, or when `/PTP_action` is missing.
4. **Which sliders are followed:** rqt keeps sending the slider values as they are, also old values left over from earlier.
   To keep the arm from jumping to an old value, the bridge follows a slider only if **(a)** its value equals the robot pose,
   or **(b)** the slider **has been moved** since the motion was switched on. An old slider value far from the robot that nobody
   touched is **ignored**, and the log says
   `rqt slider(s) J1, J3 are away from the robot pose and have not been moved: ignored`. So just **move the slider you want**;
   to start from the robot pose on all sliders, press the rqt power button off and on. The rule is applied again after every
   stop. What is followed can be seen with `ros2 topic echo /arm_bridge/status`.
5. Move **one slider, a little and slowly**. The arm moves once the slider has rested for about 0.25 s (at most 1 s while
   dragging). Do not drag the arm by hand while the motion is on: it goes back to the slider value.
6. **Gripper:** the 5th slider (`magician_joint_prismatic_l`, 0 – 13.5 mm) is a switch. Move it **above 10 mm = open**,
   **below 3.5 mm = close** (one `/dobot_gripper_service` call each time it crosses the threshold; in between nothing
   happens). The gripper only moves when the motion is on and its slider is followed (step 4), not while the arm is moving,
   and not right after. The robot has no jaw sensor, so the slider shows the **last command**, not the real position. At start
   the slider shows "closed" although the jaws may be open: to close them, first move the slider up, then down. The
   Open/Close buttons of the stock Control Panel of this repository can still be used (but see the note on the bridge below).
7. Stop: `ros2 service call /arm_bridge/stop std_srvs/srv/Trigger` (cancels the running goal and switches the motion off), or
   the power switch of the robot.

Note: while the motion is on and the gripper slider is followed, the **slider decides**; the bridge sets the jaws back to the
slider value if something else changes them (for example the Control Panel buttons). Stop the bridge first if you want to use
those buttons.

## Safety mode

A servo driven into its mechanical stop can strip its gear. The ranges published for the Magician differ between sources
(base 90° to 135°, rear arm 0–85° or −5–90°, tool rotation 90° to 140°), and the limits of this stack (base ±125°) are wider
than some of them. Therefore the default is the **narrowest range** minus a 2° margin:

| Joint | Stack / validator | **Safe range (default)** |
|---|---|---|
| J1 base | ±125° | **−88° … +88°** |
| J2 rear arm | −5° … 90° | **2° … 83°** |
| J3 forearm (relative to J2) | −15° … 70° | **−13° … 68°** |
| θ3 = J2 + J3 | −15° … 70° | **−8° … 68°** |
| J4 tool rotation | ±150° | **−88° … +88°** |

* A command never goes beyond the safe range. The launch file also publishes the URDF with these ranges as joint limits, so
  the **rqt sliders, the "position within limits" bars of the monitor and the green region in RViz** show only what is allowed.
* A joint that already is outside the safe range (for example the base dragged by hand to 100°) **may move back in, but
  not further out**. A pose outside the validator range (±125° and so on, including the folded pose after power-up) is
  refused altogether.
* The bridge logs `SAFETY MODE: J1 limited to the safe range` when a command is cut.
* **Change the ranges** in [config/safety.yaml](config/safety.yaml) (values must be floats, `-90.0` not `-90`), then restart the
  launch, or use `safety_config:=/path/file.yaml`. Widen them only after you know the stops of your own unit (move slowly by
  hand with the unlock button while watching the monitor).
* **Not** protected: the stock Control Panel (jog buttons), a direct `ros2 service call` to the stack, or any other program
  that uses `/PTP_action` without going through the bridge. The validator of the stack only checks its wide ranges.

## Protection layers

| Layer | What it does |
|---|---|
| Off by default | Without `motion:=true` or `/arm_bridge/enable` there is no motion. |
| Preconditions | Refuse when there are alarms, `/joint_states` is stale, the pose is outside the validator range, or the PTP server is missing. |
| Stale sliders | A slider (gripper included) is followed only if it equals the robot pose or has been moved; an old value far away is ignored. |
| Safe range | The target is clamped to the safe range above, including θ3 = J2 + J3 (J2 and J3 interact). A joint already outside may only go back. |
| Table | The motion is shortened at the last point where the gripper tip is still `clearance` (15 mm) above the table. The validator of the stock stack does not check the table (the code is commented out). |
| Speed | Ratio ≤ 0.3 (`velocity_ratio`); the rqt "speed scaling" slider lowers it further. |
| One goal | The PTP server keeps its goal in shared variables, so goals are sent one at a time, with a 0.4 s pause after each. |
| Watchdog | A goal that does not finish in time is cancelled and the motion is switched off; the same when an alarm appears during a motion or a goal is rejected. |

Parameters of `arm_bridge`: `motion_enabled`, `velocity_ratio`, `velocity_ratio_min`, `acceleration_ratio`, `clearance_mm`,
`deadband_deg`, `arm_tolerance_deg`, `slider_moved_deg`, `debounce_s`, `max_wait_s`, `settle_s`, `min_goal_time_s`,
`require_in_range`, `tip_below_flange_mm`, `gripper_keep_compressor` (default `false`, same as the Control Panel buttons),
`gripper_tolerance_m`, and the safe ranges in `config/safety.yaml` (`safe_limits_deg`, `safe_theta3_deg`,
`safety_margin_deg`, `validator_limits_deg`, `validator_theta3_deg`).
Launch arguments: `motion`, `velocity_ratio`, `clearance`, `tool`, `rviz`, `region`, `bringup`, `allow_network`,
`safety_config`.

## Assumptions to be aware of

* **"rqt slider" = the joint position sliders** of `rqt_joint_trajectory_controller` (as in the simulation). The stock Control
  Panel of this repository only has speed sliders and jog buttons.
* The **gripper** is pneumatic (open/close, not a position), so the gripper slider behaves as a switch with a dead zone of
  3.5 – 10 mm. The real state of the jaws cannot be read from the robot.
* The **table height** comes from the URDF (131.3 mm below the shoulder axis). If your robot stands on a base/box, or the
  gripper tip differs by 5–10 mm from the URDF, raise `clearance`.
* **The TCP of the stock stack ≠ the TCP of v3.** The driver reports the tip of the forearm (flange without offset); v3 uses
  the gripper tip (104.8 mm below the flange). A difference of about (60, 0, −104.8) mm in the "cross-check" panel of the
  monitor is normal. Do not press "Align TCP offset to driver" if you want the TCP at the gripper tip.
* **J3** in the URDF/rqt is relative to the rear arm; the Dobot API uses θ3 = J2 + J3 (absolute). The bridge converts it.
* A MOVJ_ANGLE motion is a straight line in joint space, not a straight line in Cartesian space.

## Tests

```bash
python3 -m pytest dobot_real_control/test -q                     # safety logic, safe URDF, port choice (no robot)
python3 dobot_real_control/test/integration_check.py              # bridge + FAKE robot in domain 77 (rqt, stale sliders, safety mode, gripper, table, stop, refusals)
```

Tested:

* 27 unit tests and **40 of 40** integration checks with a fake robot (`test/fake_dobot.py`): rqt finds the controller with
  5 joints, the sliders are limited to the safe range, stale sliders are ignored and moved sliders are followed, safety mode
  (base 200° → 88°, a base already at 100° may only come back), gripper slider (dead zone, one call per crossing, inactive
  while the motion is off), table limit, stop, refusal on alarms, folded pose and rejected goals.
* The real stack was run **read-only** (`motion:=false`): `/joint_states`, alarms, RViz, the v3 monitor and rqt work. The
  validator service of the stock stack accepted a target in the form the bridge sends (evaluation only, no motion) and refused
  one outside its range. The gripper service was called on the real robot (open, then close): the replies were successful and
  the gripper node published its status; the physical motion of the jaws was not observed during that test.
* **Not verified on the real robot:** an arm motion commanded by the bridge through the real PTP server (the bridge was only
  tested against a fake PTP server), the gripper moving from the slider path, and the safe ranges against the mechanical
  stops of a specific unit (the numbers come from non-uniform public specifications, not from measurement). Start with small,
  slow motions.

## Troubleshooting

* **The bringup does not work / `state_publisher` dies after a while:** the USB link of the robot dropped briefly and came
  back as `/dev/ttyUSB1`, because `/dev/ttyUSB0` was still held by the running stack processes. The original driver only
  opened `/dev/ttyUSB0`. Now `dobot_driver` uses `DOBOT_PORT` if set, then `/dev/ttyUSB0` if it exists, then the only
  `/dev/ttyUSB*` if there is exactly one (`dobot_driver/port.py`). If the robot and another USB serial device (for
  example a lidar) are plugged in at the same time, point to the port: `export DOBOT_PORT=/dev/ttyUSB1`. Recovery after a
  USB drop:
  1. Ctrl+C the running launch, then `./dobot_real_control/tools/check_robot_port.sh` (it only prints). Processes still
     listed with `(deleted)` (homing, PTP, gripper, suction) are leftovers of the old stack: stop them with `kill <pid>`.
  2. Start the launch again. A USB drop means the stack must be restarted; the bridge and the driver do not reconnect by
     themselves.
  3. If it repeats: check the USB cable and the power supply of the robot (kernel log: `USB disconnect`,
     `cp210x_open - Unable to enable UART` with status `-71` is a USB protocol error, typically a bad cable or contact).
* `AttributeError: module 'numpy' has no attribute 'float'` when `state_publisher`, `PTP_server` or the validator start: the apt
  package `transforms3d` 0.3.1 does not fit numpy 1.26 in `~/.local`. Fixed with `pip install --user --no-deps transforms3d==0.4.1`
  (the version already written in the `requirements.txt` of this repository).
* `alarms_analyzer` dies because the package `diagnostic_aggregator` is not installed (a diagnostics display only, not needed):
  `sudo apt install ros-humble-diagnostic-aggregator ros-humble-rqt-robot-monitor` if you want it.
* After Ctrl+C some child launches (homing, validator, PTP) sometimes stay alive and hold the serial port. Check
  `pgrep -af "homing_server|trajectory_validator|PTP_server"` and stop what is left before starting again.
* The stock `dobot_bringup` installs its launch file straight into `share/dobot_bringup/` (no `launch/` folder).
* At start `dobot_bringup` clears the alarms and writes the initial configuration to the robot (end effector 0,0,0; PTP speed
  parameters). There is no motion.
