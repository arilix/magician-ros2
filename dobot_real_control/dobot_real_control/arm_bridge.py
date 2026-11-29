#!/usr/bin/env python3
"""Lets rqt_joint_trajectory_controller drive the REAL Dobot Magician.

rqt_joint_trajectory_controller talks to a ros2_control `joint_trajectory_controller`. The real stack has none, so this node
plays that role towards rqt and translates what it receives into what the real stack understands:

    rqt sliders --/arm_controller/joint_trajectory--> arm_bridge --/PTP_action (MOVJ_ANGLE, degrees)--> PTP server --> robot
    rqt         <--/arm_controller/controller_state-- arm_bridge <-------------- /joint_states (real robot, 20 Hz)

It provides (what rqt looks for):  /controller_manager/{list_controllers, list_controller_types, load_controller,
unload_controller, switch_controller, reload_controller_libraries}, one controller `arm_controller` (always "active") and
the topics /arm_controller/controller_state and /arm_controller/joint_trajectory.

The gripper is the fifth joint (magician_joint_prismatic_l, 0 .. 13.5 mm) of the controller: the real gripper is pneumatic,
so the slider is a switch. Above 10 mm it calls /dobot_gripper_service "open", below 3.5 mm "close" (once per crossing, never
while the arm moves, and only when the motion is on and the slider is followed). The slider shows the last commanded state: the robot has no
sensor for the jaws.

Safety (see safety.py), on top of the validator of the real stack:
  * no motion at all until it is switched on (`motion_enabled`, or the service ~/enable);
  * it refuses to switch on while the arm is outside the hard joint ranges (e.g. in the folded rest pose after
    power-up: home the robot first) or while alarms are active;
  * SAFETY MODE: every target is clamped inside the safe ranges of config/safety.yaml (base +-88 deg and so on, narrower
    than what the validator accepts) so that no servo is driven into its mechanical stop (gear damage); a joint that already is
    outside its safe range may only move back in. The launch file gives rqt, RViz and the monitor the same ranges;
  * the move is shortened where the gripper tip would come closer to the table than `clearance_mm`;
  * stale sliders never make the arm jump: rqt keeps sending whatever its sliders show, so after switching on a slider is
    followed only when it matches the robot's pose or when it has been moved since (a left-over value far from the robot that
    nobody touched is ignored, and the log says which sliders); the same after every stop or automatic switch-off;
  * only one goal at a time (the PTP server keeps its goal in shared variables), limited speed (`velocity_ratio`), and a
    watchdog that cancels a goal that has not finished in time;
  * ~/stop (std_srvs/Trigger) cancels the running goal and switches the motion off.
The rqt "speed scaling" slider lowers the speed further (never above `velocity_ratio`).
"""
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import (ListControllers, ListControllerTypes, LoadController, ReloadControllerLibraries,
                                         SwitchController, UnloadController)
from dobot_msgs.action import PointToPoint
from dobot_msgs.msg import DobotAlarmCodes
from dobot_msgs.srv import GripperControl
from dobot_visualization_tools_v2.kinematics import ArmParams
from dobot_visualization_tools_v2.urdf_robot import UrdfRobot, load_link_meshes, tool_tip
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory

from . import safety as sf

JOINTS = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4')
GRIPPER = 'magician_joint_prismatic_l'
CONTROLLER_JOINTS = JOINTS + (GRIPPER,)
GRIPPER_OPEN_M = 0.0135             # URDF upper limit of the jaw joint
GRIPPER_OPEN_ABOVE = 0.0100         # slider above this: "open"; below GRIPPER_CLOSE_BELOW: "close"; in between: no change
GRIPPER_CLOSE_BELOW = 0.0035
CONTROLLER_TYPE = 'joint_trajectory_controller/JointTrajectoryController'
MOVJ_ANGLE = 4
REFERENCE_SPEED_DEG_S = 140.0       # joint speed of the PTP server at ratio 1.0 (dobot_motion/config: JT*_vel)


class ArmBridge(Node):
    def __init__(self):
        super().__init__('arm_bridge')
        p = self.declare_parameter
        self.controller = p('controller_name', 'arm_controller').value
        self.motion_enabled = bool(p('motion_enabled', False).value)
        self.require_in_range = bool(p('require_in_range', True).value)
        self.clearance = float(p('clearance_mm', 15.0).value)
        self.ratio_max = float(p('velocity_ratio', 0.3).value)
        self.ratio_min = float(p('velocity_ratio_min', 0.05).value)
        self.accel_ratio = float(p('acceleration_ratio', 0.3).value)
        self.deadband = math.radians(float(p('deadband_deg', 0.5).value))
        self.arm_tolerance = math.radians(float(p('arm_tolerance_deg', 2.0).value))   # a slider this close to the robot is in sync
        self.moved_threshold = math.radians(float(p('slider_moved_deg', 0.05).value))  # a slider change this big = touched
        self.debounce = float(p('debounce_s', 0.25).value)          # send when the sliders have rested this long ...
        self.max_wait = float(p('max_wait_s', 1.0).value)           # ... or the target has been pending this long
        self.min_goal_time = float(p('min_goal_time_s', 4.0).value)
        self.settle = float(p('settle_s', 0.4).value)               # pause after a goal: joint_states (20 Hz) catch up
        self.state_timeout = float(p('state_timeout_s', 0.5).value)
        self.base_frame = p('base_frame', 'magician_base_link').value
        self.tool_frame = p('tool_frame', 'magician_link_gripper_core').value
        self.fixed_tip_mm = float(p('tip_below_flange_mm', 0.0).value)   # > 0: use this instead of measuring the meshes
        # safety mode (config/safety.yaml): J1, J2, J3 (relative), J4 as [min, max] pairs; floats, e.g. -90.0 not -90
        self.safe_limits = sf.pairs(p('safe_limits_deg', [v for pair in sf.SAFE_LIMITS_DEG for v in pair]).value)
        self.safe_theta3 = tuple(float(v) for v in p('safe_theta3_deg', list(sf.SAFE_THETA3_DEG)).value)
        self.safety_margin = float(p('safety_margin_deg', 2.0).value)
        self.validator_limits = sf.pairs(p('validator_limits_deg', [v for pair in sf.HARD_LIMITS_DEG for v in pair]).value)
        self.validator_theta3 = tuple(float(v) for v in p('validator_theta3_deg', list(sf.HARD_THETA3_DEG)).value)
        self.grip_keep_compressor = bool(p('gripper_keep_compressor', False).value)    # same as the Control Panel buttons
        self.grip_tolerance = float(p('gripper_tolerance_m', 0.003).value)
        # False: the gripper slider is ignored. The monitor window runs the pneumatics itself (partial strokes), and the
        # open / close switch of this bridge would then fight it (it closed the jaws again after a partial opening).
        self.follow_gripper_slider = bool(p('gripper_slider', True).value)

        self.safety = None
        self.present = {}                   # joint name -> position [rad], relative J3
        self.present_time = 0.0
        self.alarms = []                    # active alarm codes
        self.alarms_seen = False
        self.desired = None                 # q the operator asks for (None: nothing pending)
        self.moved = (False,) * 4           # which joints the operator moved (differ from the present pose)
        self.honored = [False] * 4          # sliders of J1..J4 the robot follows (in sync with it, or moved by the operator)
        self.grip_honored = False
        self.first_seen = {}                # first slider value seen after switching on, to notice that a slider was moved
        self.speed_request = None           # rad/s implied by the trajectory duration rqt asked for
        self.last_command = None            # raw slider values of the last command, to see when the sliders move
        self.desired_change = 0.0
        self.pending_since = None
        self.goal = None                    # (goal handle, start time, timeout) while a goal is running
        self.sending = False
        self.settle_until = 0.0
        self.grip_want = None               # 'open' / 'close' as shown by the gripper slider
        self.grip_change = 0.0
        self.grip_busy = None               # time the running gripper service call started
        self.grip_hold_until = 0.0
        self.last_warn = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, 'robot_description', self._on_description, latched)
        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)
        self.create_subscription(DobotAlarmCodes, 'dobot_alarms', self._on_alarms, 10)
        self.create_subscription(JointTrajectory, f'/{self.controller}/joint_trajectory', self._on_command, 10)
        self.state_pub = self.create_publisher(JointTrajectoryControllerState, f'/{self.controller}/controller_state', 10)

        cm = '/controller_manager'
        self.create_service(ListControllers, f'{cm}/list_controllers', self._list_controllers)
        self.create_service(ListControllerTypes, f'{cm}/list_controller_types', self._list_types)
        self.create_service(LoadController, f'{cm}/load_controller', self._ok_response)
        self.create_service(UnloadController, f'{cm}/unload_controller', self._ok_response)
        self.create_service(SwitchController, f'{cm}/switch_controller', self._ok_response)
        self.create_service(ReloadControllerLibraries, f'{cm}/reload_controller_libraries', self._ok_response)
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.create_service(Trigger, '~/stop', self._on_stop)

        self.ptp = ActionClient(self, PointToPoint, '/PTP_action', callback_group=ReentrantCallbackGroup())
        self.gripper_client = self.create_client(GripperControl, '/dobot_gripper_service',
                                                 callback_group=ReentrantCallbackGroup())
        self.status_pub = self.create_publisher(String, '~/status', 1)
        self.create_timer(1.0, self._publish_status)
        self.create_timer(0.05, self._publish_state)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'arm_bridge ready, motion {"ENABLED" if self.motion_enabled else "OFF (read-only)"}. '
            f'Waiting for /robot_description and /joint_states ...')

    # ---- helpers ----------------------------------------------------------------------------------------------------
    def _motion_off(self):
        """Motion off. It has to be switched on again, and every slider is judged again (in sync or moved)."""
        self.motion_enabled = False
        self._forget_sliders()
        self.desired, self.pending_since = None, None
        self.grip_want = None

    def _forget_sliders(self):
        self.honored, self.grip_honored, self.first_seen = [False] * 4, False, {}

    def _publish_status(self):
        following = [f'J{i + 1}' for i, h in enumerate(self.honored) if h] + (['gripper'] if self.grip_honored else [])
        msg = String()
        msg.data = (f'motion={"ON" if self.motion_enabled else "OFF"} following={",".join(following) or "none"} '
                    f'goal={"running" if self.goal is not None else "idle"} alarms={self.alarms} '
                    f'protection={"ready" if self.safety is not None else "waiting for /robot_description"}')
        self.status_pub.publish(msg)

    def _warn(self, key, text, every=3.0):
        now = time.monotonic()
        if now - self.last_warn.get(key, -1e9) >= every:
            self.last_warn[key] = now
            self.get_logger().warn(text)

    def _q(self):
        """Present joints (J1, J2, J3 relative, J4) in rad, or None when unknown or stale."""
        if not all(j in self.present for j in JOINTS) or time.monotonic() - self.present_time > self.state_timeout:
            return None
        return tuple(self.present[j] for j in JOINTS)

    # ---- inputs -----------------------------------------------------------------------------------------------------
    def _on_description(self, msg):
        if self.safety is not None:
            return
        try:
            robot = UrdfRobot(msg.data)
            table = robot.table_z(self.base_frame)
            if self.fixed_tip_mm > 0.0:
                tip_dz = -self.fixed_tip_mm
            else:
                tool = robot.descendants(self.tool_frame)
                tip = tool_tip(robot, load_link_meshes(robot, links=tool), self.tool_frame)
                if tip is None:
                    raise ValueError(f"no meshes below '{self.tool_frame}' (is the gripper in the URDF?)")
                tip_dz = float(tip[2])
            if table is None:
                raise ValueError(f"no table (parent link) below '{self.base_frame}'")
        except (ET.ParseError, KeyError, ValueError) as exc:
            self.get_logger().error(f'cannot set up the protection from /robot_description: {exc!r}')
            return
        try:
            self.safety = sf.Safety(ArmParams(dz=tip_dz), table_z=float(table), clearance=self.clearance,
                                    limits_deg=self.validator_limits, theta3_abs_deg=self.validator_theta3,
                                    safe_limits_deg=self.safe_limits, safe_theta3_deg=self.safe_theta3,
                                    margin_deg=self.safety_margin)
            bounds, theta_bounds = sf.safe_bounds_deg(self.safety), sf.safe_theta3_bounds_deg(self.safety)
        except ValueError as exc:
            self.safety = None
            self.get_logger().error(f'invalid safety ranges (config/safety.yaml): {exc}')
            return
        self.get_logger().info(
            f'protection ready: gripper tip {-tip_dz:.1f} mm below the flange, table at z = {table:.1f} mm, tip kept at '
            f'least {self.clearance:.0f} mm above it. SAFETY MODE, commands are limited to (deg): '
            + ', '.join(f'J{i + 1} {lo:g}..{hi:g}' for i, (lo, hi) in enumerate(bounds))
            + f', theta3 = J2 + J3 {theta_bounds[0]:g}..{theta_bounds[1]:g}')

    def _on_joint_states(self, msg):
        self.present.update(zip(msg.name, msg.position))
        self.present_time = time.monotonic()

    def _on_alarms(self, msg):
        self.alarms = list(msg.alarms_list)
        self.alarms_seen = True

    def _on_command(self, msg):
        """rqt repeats the slider values at 10 Hz. A joint whose command is within the dead band of the present
        position is not moved at all (it keeps exactly the present position); only the sliders that differ move."""
        if not msg.points:
            return
        point = msg.points[-1]                       # rqt sends one point; the last one is the final target
        q = self._q()
        if q is None or self.safety is None:
            return
        if not self.motion_enabled:
            return
        everything = dict(zip(msg.joint_names, point.positions))
        command = {name: position for name, position in everything.items() if name in JOINTS}
        grip = everything.get(GRIPPER) if self.follow_gripper_slider else None
        raw = tuple(command.get(j) for j in JOINTS)
        self._follow_sliders(command, grip, q)
        if grip is not None and self.grip_honored:   # the gripper slider is a switch with a dead zone in between
            want = 'open' if grip >= GRIPPER_OPEN_ABOVE else 'close' if grip <= GRIPPER_CLOSE_BELOW else self.grip_want
            if want != self.grip_want:
                self.grip_want, self.grip_change = want, time.monotonic()
        wanted, moved = list(q), [False] * 4
        for i, j in enumerate(JOINTS):
            if j in command and self.honored[i] and abs(command[j] - q[i]) > self.deadband:
                wanted[i], moved[i] = command[j], True
        if not any(moved):
            self.desired, self.moved, self.last_command, self.pending_since = None, tuple(moved), raw, None
            return
        changed = self.last_command is None or any(
            (a is None) != (b is None) or (a is not None and abs(a - b) > 1e-4) for a, b in zip(raw, self.last_command))
        if changed:
            self.desired_change = time.monotonic()
            if self.pending_since is None:
                self.pending_since = self.desired_change
        duration = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        self.speed_request = (max(abs(w - c) for w, c, m in zip(wanted, q, moved) if m) / duration
                              if duration > 1e-3 else None)
        self.desired, self.moved, self.last_command = tuple(wanted), tuple(moved), raw

    def _follow_sliders(self, command, grip, q):
        """Decides which sliders the robot follows. rqt keeps sending whatever its sliders show, also values left over from
        earlier. A slider is followed once it matches the robot's pose (rqt's power button off and on does that for all of
        them) or once it has been moved since the motion was switched on. A left-over value far from the robot that nobody
        touched is ignored: following it would make the arm jump there."""
        ignored = []
        for i, j in enumerate(JOINTS):
            if j not in command or self.honored[i]:
                continue
            value = command[j]
            first = self.first_seen.setdefault(j, value)
            if abs(value - q[i]) <= self.arm_tolerance:
                self.honored[i] = True
                self.get_logger().info(f'slider J{i + 1} is followed now (it matches the robot pose)')
            elif abs(value - first) > self.moved_threshold:
                self.honored[i] = True
                self.get_logger().info(f'slider J{i + 1} is followed now (it was moved)')
            else:
                ignored.append(f'J{i + 1}')
        if grip is not None and not self.grip_honored:
            first = self.first_seen.setdefault(GRIPPER, grip)
            if abs(grip - self.present.get(GRIPPER, 0.0)) <= self.grip_tolerance:
                self.grip_honored = True
                self.get_logger().info('gripper slider is followed now (it matches the jaws)')
            elif abs(grip - first) > 2e-4:
                self.grip_honored = True
                self.get_logger().info('gripper slider is followed now (it was moved)')
            else:
                ignored.append('gripper')
        if ignored:
            self._warn('ignored', 'rqt slider(s) ' + ', '.join(ignored) + ' are away from the robot pose and have not been '
                                  'moved: ignored (a left-over value would make the arm jump). Move the slider to use it, or '
                                  'press the power button off and on in rqt to start from the robot pose.', every=5.0)

    # ---- what rqt looks for -----------------------------------------------------------------------------------------
    def _list_controllers(self, request, response):
        state = ControllerState()
        state.name = self.controller
        state.state = 'active'
        state.type = CONTROLLER_TYPE
        state.claimed_interfaces = [f'{j}/position' for j in CONTROLLER_JOINTS]
        state.required_command_interfaces = list(state.claimed_interfaces)
        state.required_state_interfaces = list(state.claimed_interfaces)
        response.controller = [state]
        return response

    def _list_types(self, request, response):
        response.types = [CONTROLLER_TYPE]
        response.base_classes = ['controller_interface::ControllerInterfaceBase']
        return response

    def _ok_response(self, request, response):
        response.ok = True
        return response

    def _publish_state(self):
        q = self._q()
        if q is None:
            return
        msg = JointTrajectoryControllerState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = list(CONTROLLER_JOINTS)
        grip = self.present.get(GRIPPER, 0.0)
        wanted_grip = {'open': GRIPPER_OPEN_M, 'close': 0.0}.get(self.grip_want, grip)
        msg.feedback.positions = [float(v) for v in q] + [float(grip)]
        msg.reference.positions = [float(v) for v in (self.desired if self.desired is not None else q)] + [float(wanted_grip)]
        self.state_pub.publish(msg)

    # ---- switching the motion on and off ----------------------------------------------------------------------------
    def _check_ready(self):
        """None when motion may be switched on, else the reason why not."""
        if self.safety is None:
            return 'the protection is not ready yet (no /robot_description)'
        q = self._q()
        if q is None:
            return 'no fresh /joint_states from the robot'
        if self.alarms:
            return f'the robot reports alarms {self.alarms} (clear them / home the robot first)'
        if not self.alarms_seen:
            return 'no /dobot_alarms received yet'
        if not self.ptp.server_is_ready():
            return 'the PTP action server (/PTP_action) is not available'
        problems = sf.violations(self.safety, q) if self.require_in_range else []
        if problems:
            return ('the arm is outside the allowed joint ranges (' + '; '.join(problems) + '): run the homing service '
                    'first (ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure)')
        return None

    def _on_enable(self, request, response):
        if not request.data:
            self._motion_off()
            self._cancel_goal('motion switched off')
            response.success, response.message = True, 'motion OFF'
            return response
        reason = self._check_ready()
        if reason is not None:
            self._motion_off()
            response.success, response.message = False, 'refused: ' + reason
            self.get_logger().warn(response.message)
            return response
        self.desired, self.moved, self.pending_since = None, (False,) * 4, None
        self._forget_sliders()
        self.motion_enabled = True
        response.success = True
        response.message = ('motion ON: sliders that match the robot pose are followed at once, the others after you move '
                            'them. Do not guide the arm by hand while the motion is on: it returns to the slider values')
        self.get_logger().info('motion ENABLED (sliders are followed when they match the robot or after they are moved)')
        return response

    def _on_stop(self, request, response):
        self._motion_off()
        self.desired, self.pending_since = None, None
        cancelled = self._cancel_goal('stop requested')
        response.success = True
        response.message = 'motion OFF' + (', running goal cancelled' if cancelled else '')
        self.get_logger().warn(response.message)
        return response

    def _cancel_goal(self, why):
        if self.goal is None:
            return False
        handle = self.goal[0]
        self.get_logger().warn(f'cancelling the running goal: {why}')
        handle.cancel_goal_async()
        return True

    # ---- the control step -------------------------------------------------------------------------------------------
    def _tick(self):
        now = time.monotonic()
        if self.goal is not None:
            _, started, timeout = self.goal
            if self.alarms:
                self._warn('alarms', f'robot alarms {self.alarms} during the move: cancelling it, motion switched OFF')
                self._motion_off()
                self._cancel_goal('alarm')
            elif now - started > timeout:
                self._warn('watchdog', f'goal not finished after {timeout:.0f} s: cancelling it, motion switched OFF')
                self._motion_off()
                self._cancel_goal('watchdog')
            return
        self._gripper_step(now)
        if (self.sending or self.grip_busy is not None or now < self.settle_until or not self.motion_enabled
                or self.desired is None or self.safety is None):
            return
        q = self._q()
        if q is None:
            self._warn('stale', 'no fresh /joint_states: not moving')
            return
        if self.alarms:
            self._warn('alarms', f'robot alarms {self.alarms}: not moving, motion switched OFF')
            self._motion_off()
            return
        settled = now - self.desired_change >= self.debounce
        waited = self.pending_since is not None and now - self.pending_since >= self.max_wait
        if not (settled or waited):
            return

        target = sf.clamp(self.safety, self.desired, self.moved, present=q)
        limited_joints = [f'J{i + 1}' for i, (want, got, m) in enumerate(zip(self.desired, target, self.moved))
                          if m and abs(want - got) > math.radians(0.05)]
        if limited_joints:
            self._warn('safe', 'SAFETY MODE: ' + ', '.join(limited_joints) + ' limited to the safe range (config/safety.yaml)')
        problems = sf.violations(self.safety, target)
        if problems:                                # cannot happen with a feasible range; never send such a goal
            self._warn('target', 'target outside the allowed ranges even after clamping: ' + '; '.join(problems))
            self.desired = None
            return
        if self.require_in_range and sf.violations(self.safety, q):
            self._warn('range', 'the arm left the allowed joint ranges: motion switched OFF')
            self._motion_off()
            return
        limited, fraction = sf.limit_path(self.safety, q, target)
        if fraction < 1.0:
            self._warn('table', f'target stopped at {fraction * 100:.0f}% of the move: the gripper tip would come closer '
                                f'than {self.clearance:.0f} mm to the table')
        delta = max(abs(a - b) for a, b in zip(limited, q))
        self.pending_since = None
        if fraction >= 1.0:
            self.desired = None                      # consumed (the sliders repeat it while it is not reached)
        if delta < self.deadband:
            return
        speed = self.speed_request
        ratio = self.ratio_max if speed is None else speed / math.radians(REFERENCE_SPEED_DEG_S)
        ratio = min(max(ratio, self.ratio_min), self.ratio_max)
        self._send(limited, delta, ratio)

    def _gripper_state(self):
        return 'open' if self.present.get(GRIPPER, 0.0) > GRIPPER_OPEN_M / 2.0 else 'close'

    def _gripper_step(self, now):
        """Calls the gripper service once when the slider asks for the other state (only with the motion on and the slider followed,
        never during or right after an arm move, one call at a time)."""
        if self.grip_busy is not None and now - self.grip_busy > 5.0:
            self._warn('gripper', 'the gripper service did not answer in 5 s')
            self.grip_busy = None
        if (self.grip_want is None or self.grip_busy is not None or not self.motion_enabled or not self.grip_honored
                or self.sending or now < self.settle_until or now < self.grip_hold_until
                or self.grip_want == self._gripper_state() or now - self.grip_change < self.debounce):
            return
        if not self.gripper_client.service_is_ready():
            self._warn('gripper', '/dobot_gripper_service is not available: the gripper does not move')
            return
        request = GripperControl.Request()
        request.gripper_state = self.grip_want
        request.keep_compressor_running = self.grip_keep_compressor
        self.grip_busy = now
        self.get_logger().info(f'gripper {self.grip_want.upper()}')
        self.gripper_client.call_async(request).add_done_callback(self._on_gripper_done)

    def _on_gripper_done(self, future):
        self.grip_busy = None
        self.grip_hold_until = time.monotonic() + 1.0           # joint_states show the new jaw state meanwhile
        try:
            reply = future.result()
            if not reply.success:
                self.get_logger().warn(f'gripper service: {reply.message}')
        except Exception as exc:                    # noqa: BLE001
            self.get_logger().warn(f'gripper service failed: {exc!r}')

    def _send(self, q, delta, ratio):
        if not self.ptp.server_is_ready():
            self._warn('server', '/PTP_action is not available: not moving')
            return
        goal = PointToPoint.Goal()
        goal.motion_type = MOVJ_ANGLE
        goal.target_pose = [float(v) for v in sf.to_api_degrees(q)]
        goal.velocity_ratio = max(0.01, round(ratio * 100.0) / 100.0)
        goal.acceleration_ratio = max(0.01, round(min(self.accel_ratio, ratio) * 100.0) / 100.0)
        expected = math.degrees(delta) / (REFERENCE_SPEED_DEG_S * max(goal.velocity_ratio, 0.01))
        timeout = self.min_goal_time + 3.0 * expected
        self.sending = True
        self.get_logger().info(
            'goal MOVJ_ANGLE ' + ' '.join(f'{v:7.2f}' for v in goal.target_pose)
            + f' deg, speed {goal.velocity_ratio:.2f}, timeout {timeout:.0f} s')
        future = self.ptp.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(f, timeout))

    def _on_goal_response(self, future, timeout):
        self.sending = False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn('the PTP server REJECTED the goal (see its log: validator, alarms or ratio); '
                                   'motion switched OFF')
            self._motion_off()
            return
        self.goal = (handle, time.monotonic(), timeout)
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        self.goal = None
        self.settle_until = time.monotonic() + self.settle
        try:
            achieved = list(future.result().result.achieved_pose)
            self.get_logger().info('goal finished, pose ' + ' '.join(f'{v:7.2f}' for v in achieved) + ' deg')
        except Exception as exc:                    # noqa: BLE001 - a lost result must never leave the bridge stuck
            self.get_logger().warn(f'goal result unavailable: {exc!r}')

    def shutdown(self):
        """Called on exit: a goal in progress is cancelled so that the arm does not keep going without a controller."""
        self._motion_off()
        if self.goal is not None:
            try:
                self.goal[0].cancel_goal_async()
            except Exception:                       # noqa: BLE001
                pass


def main(args=None):
    rclpy.init(args=args)
    node = ArmBridge()
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        time.sleep(0.2)
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:                           # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
