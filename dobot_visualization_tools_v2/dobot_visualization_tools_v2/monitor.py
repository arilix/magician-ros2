#!/usr/bin/env python3
"""Dobot Magician forward-kinematics monitor.

Read-only: it only subscribes to topics (joint states, driver TCP, robot description) and never publishes anything,
so it is safe to run next to the control panel. The robot in the side/top views is drawn from the URDF meshes.
"""
import os

# A display does tiny numpy operations at a high rate; OpenBLAS would spin extra threads at 100 % for them.
for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')

import math  # noqa: E402
import signal  # noqa: E402
import sys  # noqa: E402
import threading
import time
from dataclasses import replace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from dobot_msgs.srv import GripperControl, GripperMove, SuctionCupControl
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import theme
from .control import ControlCard
from .gl_view import SIDE, TOP, RegionShape, RobotView, ViewData
from .kinematics import ArmParams, J3_ABSOLUTE, J3_RELATIVE
from .model import LIMIT_PRESETS, MANUAL_LIMITS_DEG, URDF_LIMITS_DEG, MonitorModel
from .workspace import boundary_loops, domain_triangles, radial_intervals
from .urdf_robot import UrdfRobot, load_link_meshes, tool_tip
from .widgets import CrossCheckCard, FormulasCard, JointsCard, MatrixCard, ParamsPanel, TcpCard, ToggleSwitch

URDF_JOINTS = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4')
CONTROL_JOINTS = URDF_JOINTS + ('magician_joint_prismatic_l',)    # the 5 joints of /arm_controller/joint_trajectory
GRIPPER_OPEN_M = 0.0135         # the bridge opens the gripper above 10 mm and closes it below 3.5 mm
GRIPPER_CLOSE_M = 0.0
SYNC_S = 0.3                    # first publish the present pose, so that the bridge follows every slider (it ignores old ones)
BURST_S = 1.6                   # then repeat the target: the bridge sends it once the value has rested for ~0.25 s
BURST_PERIOD_MS = 100
REFRESH_MS = 40                 # 25 Hz is plenty for a display
MIN_PROCESS_PERIOD = 0.009      # s: at most ~100 joint-state messages per second are processed (a simulation can publish 1 kHz)


class MonitorNode(Node):
    def __init__(self):
        super().__init__('dobot_fk_monitor')
        self.joint_topic = self.declare_parameter('joint_topic', 'joint_states').value
        self.tcp_topic = self.declare_parameter('tcp_topic', 'dobot_TCP').value
        names = self.declare_parameter('joint_names', '').value
        units = self.declare_parameter('joint_units', 'rad').value
        j3_mode = self.declare_parameter('j3_mode', J3_RELATIVE).value
        self.base_frame = self.declare_parameter('base_frame', 'magician_base_link').value
        self.tcp_frame = self.declare_parameter('tcp_frame', 'magician_link_gripper_core').value
        # v3: the TCP is the gripper's lowest point (measured on its URDF meshes) and the region is shown in the views
        self.tcp_from_gripper = bool(self.declare_parameter('tcp_from_gripper', False).value)
        self.show_region = bool(self.declare_parameter('show_region', False).value)
        self.ground_margin = float(self.declare_parameter('ground_margin_mm', 0.0).value)
        defaults = ArmParams()
        params = ArmParams(*(float(self.declare_parameter(n, getattr(defaults, n)).value)
                             for n in ('l1', 'l2', 'h', 'dx', 'dz')))
        # The TCP offset d_z the node started with. The window adds the gripper tip to THIS value; reading it from the model
        # instead would add the tip once more every time the window is rebuilt (theme switch) and the region would vanish.
        self.base_dz = params.dz
        self.model = MonitorModel(params, j3_mode if j3_mode in (J3_RELATIVE, J3_ABSOLUTE) else J3_RELATIVE,
                                  units if units in ('rad', 'deg') else 'rad')
        self.model.joint_names = [n.strip() for n in names.split(',') if n.strip()]
        self.initial_names = names
        self.on_description = lambda xml: None
        # control of the REAL robot (through arm_bridge, which keeps the safety limits); off for a read-only monitor
        self.control = bool(self.declare_parameter('control', False).value)
        self.bridge_status, self.bridge_status_time, self.reply, self.reply_time = '', 0.0, '', 0.0
        if self.control:
            self.trajectory_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
            self.enable_client = self.create_client(SetBool, '/arm_bridge/enable')
            self.stop_client = self.create_client(Trigger, '/arm_bridge/stop')
            self.gripper_client = self.create_client(GripperControl, '/dobot_gripper_service')
            self.gripper_move_client = self.create_client(GripperMove, '/dobot_gripper_move_service')
            # time the pump needs for the whole stroke; a partial opening is a timed pulse (no position sensor)
            self.gripper_full_s = float(self.declare_parameter('gripper_full_stroke_s', 0.5).value)
            self.gripper_pos = None                              # estimated opening 0 (closed) .. 1 (open)
            self.suction_client = self.create_client(SuctionCupControl, '/dobot_suction_cup_service')
            self.last_gripper, self.last_suction = '', ''       # last command sent (there is no sensor)
            self.suction_on = None
            self.gripper_pulse = None                            # (change of g, seconds) of the last partial move
            self.create_subscription(String, '/arm_bridge/status', self._on_bridge_status,
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._topic_subs = []
        self._last_processed = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        # Best effort so a read-only monitor can never slow a publisher down; deep enough to ride out a slow frame.
        self._stream_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._latched = latched
        self._description_sub = None
        self.subscribe_description()
        self.subscribe(self.joint_topic, self.tcp_topic)

    def subscribe_description(self):
        """(Re)subscribe to the latched /robot_description: a late joiner sometimes misses the one message, so the
        window asks again every few seconds until the model has arrived."""
        if self._description_sub is not None:
            self.destroy_subscription(self._description_sub)
        self._description_sub = self.create_subscription(
            String, 'robot_description', lambda msg: self.on_description(msg.data), self._latched)

    def subscribe(self, joint_topic, tcp_topic):
        for subscription in self._topic_subs:
            self.destroy_subscription(subscription)
        self.joint_topic, self.tcp_topic = joint_topic, tcp_topic
        self._topic_subs = [
            self.create_subscription(JointState, joint_topic, self._on_joint_state, self._stream_qos, raw=True),
            self.create_subscription(PoseStamped, tcp_topic, self._on_tcp, self._stream_qos),
        ]
        self.get_logger().info(f'listening to joints on {joint_topic} and TCP on {tcp_topic}')

    def _on_joint_state(self, data):
        # raw=True: the message arrives serialised and is only decoded when it is going to be used
        now = time.monotonic()
        self.model.count_message(now)               # every message counts for the 'LIVE n Hz' badge ...
        if now - self._last_processed >= MIN_PROCESS_PERIOD:     # ... but a display cannot use more than ~100 per second
            self._last_processed = now
            msg = deserialize_message(data, JointState)
            self.model.on_joint_state(msg.name, msg.position, now, count=False)

    def _on_tcp(self, msg):
        p = msg.pose.position
        self.model.on_driver_tcp(p.x, p.y, p.z)

    # ---- control (only with control:=true) -----------------------------------------------------------------------
    def _say(self, text):
        """Short message under the status line (a refusal, a warning); it disappears after a few seconds."""
        self.reply, self.reply_time = text, time.monotonic()

    def _on_bridge_status(self, msg):
        self.bridge_status, self.bridge_status_time = msg.data, time.monotonic()

    def publish_positions(self, positions):
        msg = JointTrajectory()
        msg.joint_names = list(CONTROL_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        point.time_from_start.sec = 1
        msg.points = [point]
        self.trajectory_pub.publish(msg)

    def _call(self, client, request, label, then=None):
        if not client.service_is_ready():
            self._say(f'{label}: service not available (is arm_bridge running?)')
            return

        def done(future):
            try:
                reply = future.result()
                # a success needs no message (the status line shows the new state); a refusal says why
                self._say('' if reply.success else f'{label} refused: {reply.message}')
                if reply.success and then is not None:
                    then()
            except Exception as exc:                # a dead service must not kill the monitor
                self._say(f'{label}: {exc!r}')

        client.call_async(request).add_done_callback(done)

    def set_motion(self, on):
        request = SetBool.Request()
        request.data = bool(on)
        self._call(self.enable_client, request, 'motion ON' if on else 'motion OFF')

    def stop(self):
        self._call(self.stop_client, Trigger.Request(), 'STOP')

    def _full_gripper(self, state, then=None):
        request = GripperControl.Request()
        request.gripper_state = state
        request.keep_compressor_running = False
        self.gripper_pos = 1.0 if state == 'open' else 0.0
        self.gripper_pulse = None
        self.last_gripper = f'{state.upper()} (full) at {time.strftime("%H:%M:%S")}'
        self._call(self.gripper_client, request, f'gripper {state}', then)

    def _pulse_gripper(self, direction, seconds, target):
        request = GripperMove.Request()
        request.direction = direction
        request.duration_s = float(seconds)
        self.gripper_pulse = (target - (self.gripper_pos if self.gripper_pos is not None else 0.0), seconds)
        self.gripper_pos = target
        self.last_gripper = f'about {target * 100:.0f} % open (estimated) at {time.strftime("%H:%M:%S")}'
        self._call(self.gripper_move_client, request, f'gripper {direction} {seconds:.2f} s')

    def move_gripper_to(self, target):
        """Gripper slider released at `target` (0 closed .. 1 open). The ends use the normal full-stroke service; in
        between the pump runs for a time proportional to the distance, counted from the estimated position."""
        target = min(max(float(target), 0.0), 1.0)
        if target >= 0.97:
            self._full_gripper('open')
        elif target <= 0.03:
            self._full_gripper('close')
        elif self.gripper_pos is None:
            # unknown start: close fully first (this fixes the reference), then open by the wanted part
            self._say('gripper: position unknown, closing fully first to get a reference')
            self._full_gripper('close', lambda: self._pulse_gripper('open', target * self.gripper_full_s, target))
        else:
            delta = target - self.gripper_pos
            if abs(delta) < 0.03:
                return
            self._pulse_gripper('open' if delta > 0 else 'close', abs(delta) * self.gripper_full_s, target)

    def set_suction(self, on):
        request = SuctionCupControl.Request()
        request.enable_suction = bool(on)
        self.last_suction = f'{"ON" if on else "OFF"} at {time.strftime("%H:%M:%S")}'
        self.suction_on = bool(on)
        self._call(self.suction_client, request, f'suction {"on" if on else "off"}')


class ViewFrame(QtWidgets.QFrame):
    def __init__(self, view):
        super().__init__()
        self.setObjectName('card')
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        layout.addWidget(view)


class MonitorWindow(QtWidgets.QWidget):
    description_loaded = QtCore.pyqtSignal(object)
    theme_toggle_requested = QtCore.pyqtSignal()

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.model = node.model
        self.robot = None
        self.description = None
        self.limit_preset = 'urdf'
        self.tip_offset = None                  # (x, y, z) mm of the gripper tip in the TCP frame, when measured
        self.base_dz = node.base_dz
        self._region_key = None
        self._view_signature = None
        self.flash = theme.Flash()
        self.view_data = ViewData()
        self.view_data.params = self.model.params
        self.setWindowTitle('Dobot Magician · Forward Kinematics')

        # header
        title = QtWidgets.QLabel('Dobot Magician  ·  Forward Kinematics')
        title.setStyleSheet('font-size:15pt; font-weight:600;')
        if node.control:
            subtitle_text = ('Monitor + control of the REAL robot: the Control card sends commands through arm_bridge '
                             '(safety mode, table clearance and speed limit stay active). Clear the work area first.')
        else:
            subtitle_text = ('Read-only monitor: it only reads topics and never sends commands to the robot '
                             '— safe to run together with the Control Panel.')
        subtitle = QtWidgets.QLabel(subtitle_text)
        subtitle.setWordWrap(True)
        subtitle.setStyleSheet(f'color:{theme.MUTED}; font-size:9.5pt;')
        heading = QtWidgets.QVBoxLayout()
        heading.setSpacing(2)
        heading.addWidget(title)
        heading.addWidget(subtitle)
        self.badge = QtWidgets.QLabel()
        self.badge.setTextFormat(QtCore.Qt.RichText)
        self.badge.setMinimumWidth(150)
        self.badge.setAlignment(QtCore.Qt.AlignCenter)
        self.badge.setStyleSheet(f'background:{theme.CARD}; border:1px solid {theme.CARD_BORDER}; '
                                 'border-radius:4px; padding:6px 14px; font-weight:600; font-size:10pt;')
        self.freeze_button = QtWidgets.QPushButton('Freeze')
        self.freeze_button.setCheckable(True)
        self.freeze_button.toggled.connect(self._on_freeze)
        reference_button = QtWidgets.QPushButton('Set reference')
        reference_button.clicked.connect(self.model.set_reference)
        self.theme_button = ToggleSwitch('Light', 'Dark')         # on = dark; the choice is remembered
        self.theme_button.setToolTip('Switch between the light and the dark theme (remembered)')
        self.theme_button.set_state(theme.MODE == 'dark')
        self.theme_button.set_interactive(True)
        self.theme_button.toggled.connect(lambda _on: self.theme_toggle_requested.emit())
        self.params_button = QtWidgets.QPushButton('Parameters')
        self.params_button.setCheckable(True)
        self.params_button.setToolTip('Show or hide the sidebar with the parameters and the connection settings')
        header = QtWidgets.QHBoxLayout()
        header.addLayout(heading, 1)
        for widget in (self.badge, self.freeze_button, reference_button, self.params_button, self.theme_button):
            header.addWidget(widget, 0, QtCore.Qt.AlignVCenter)

        # cards
        self.joints = JointsCard()
        self.tcp = TcpCard('gripper fingertip, from the URDF (base frame)' if node.tcp_from_gripper else None)
        self.matrix = MatrixCard()
        self.formulas = FormulasCard()
        self.cross = CrossCheckCard()
        self.side = RobotView(SIDE, self.view_data)
        self.top = RobotView(TOP, self.view_data)
        self.params_panel = ParamsPanel(self.model.params, self.model.j3_mode, self.model.units, node.joint_topic,
                                        node.tcp_topic, node.initial_names, region_option=node.show_region)

        self.control_card = ControlCard() if node.control else None
        self._burst = None                          # (target positions, sync until, burst until)
        self._cmd = None                            # (5 positions of the last command, valid until)
        left, middle, right = QtWidgets.QVBoxLayout(), QtWidgets.QVBoxLayout(), QtWidgets.QVBoxLayout()
        # every column is filled from top to bottom: the cards share the height in proportion to their content
        for card, stretch in ((self.joints, 6), (self.control_card, 0), (self.tcp, 6)):
            if card is not None:
                left.addWidget(card, stretch)
        middle.addWidget(self.formulas, 1)
        middle.addWidget(self.matrix, 0)
        right.addWidget(ViewFrame(self.side), 4)
        right.addWidget(ViewFrame(self.top), 5)
        right.addWidget(self.cross, 2)
        for column in (left, middle, right):
            column.setSpacing(10)
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(12)
        body.addLayout(left, 5)
        body.addLayout(middle, 5)
        body.addLayout(right, 6)
        # the parameters live in a sidebar on the right: hidden until the header button asks for it, no space taken meanwhile
        self.sidebar = QtWidgets.QScrollArea()
        self.sidebar.setWidgetResizable(True)
        self.sidebar.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.sidebar.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.sidebar.setFixedWidth(360)
        self.sidebar.setWidget(self.params_panel)
        self.sidebar.setVisible(False)
        body.addWidget(self.sidebar)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(10)
        layout.addLayout(header)
        body_widget = QtWidgets.QWidget()
        body_widget.setLayout(body)
        body.setContentsMargins(0, 0, 6, 0)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setWidget(body_widget)
        layout.addWidget(scroll, 1)
        self.params_button.toggled.connect(self.sidebar.setVisible)

        # wiring
        panel = self.params_panel
        panel.params_changed.connect(self._on_params)
        panel.j3_mode_changed.connect(self.model.set_j3_mode)
        panel.units_changed.connect(self.model.set_units)
        panel.limits_changed.connect(self._on_limit_preset)
        panel.topics_applied.connect(self._on_topics)
        panel.trail_toggled.connect(self._on_trail_toggled)
        panel.trail_cleared.connect(self.model.clear_trail)
        panel.region_toggled.connect(self._on_region_toggled)
        self.cross.align_requested.connect(self._on_align)
        if self.control_card is not None:
            self.joints.add_pneumatics()
            self.tcp.add_pneumatics()
            self.joints.gripper_bar.released.connect(self.node.move_gripper_to)
            self.joints.suction_bar.toggled.connect(self.node.set_suction)
            self.control_card.motion_requested.connect(self._on_motion_requested)
            self.control_card.stop_requested.connect(self._on_stop)
            for index, bar in enumerate(self.joints.bars):       # the bars of the Joints card are sliders, too
                bar.dragged.connect(lambda deg, k=index: self._on_goto(k, deg))
            self.burst_timer = QtCore.QTimer(self)
            self.burst_timer.timeout.connect(self._burst_tick)
        self.description_loaded.connect(self._on_description_loaded)
        node.on_description = self.load_description

        self._started = time.monotonic()
        self._last_resubscribe = self._started
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(REFRESH_MS)

    # ---- slots ---------------------------------------------------------------------------------------------------
    def _on_freeze(self, frozen):
        self.model.set_frozen(frozen)
        self.freeze_button.setText('Resume' if self.model.frozen else 'Freeze')
        if frozen and not self.model.frozen:        # nothing to freeze yet
            self.freeze_button.blockSignals(True)
            self.freeze_button.setChecked(False)
            self.freeze_button.blockSignals(False)

    def _on_params(self, params):
        self.model.set_params(params)

    def _on_limit_preset(self, key):
        self.limit_preset = key

    def _on_topics(self, joint_topic, tcp_topic, names):
        self.model.set_joint_names([n.strip() for n in names.split(',')])
        if joint_topic and tcp_topic:
            self.node.subscribe(joint_topic, tcp_topic)

    def _on_trail_toggled(self, shown):
        self.view_data.show_trail = shown

    def _on_region_toggled(self, shown):
        self.view_data.show_region = shown

    def _on_align(self):
        if self.model.align_to_driver():
            self.params_panel.set_params(self.model.params)

    # ---- control of the real robot ---------------------------------------------------------------------------------
    def _present5(self):
        """The 5 joints as the robot is now (rad / m), or None."""
        snap = self.model.snapshot(time.monotonic())
        if snap is None or any(name not in snap.positions for name in URDF_JOINTS):
            return None
        return [float(snap.positions.get(name, 0.0)) for name in CONTROL_JOINTS]

    def _base5(self, now):
        """Start of a new command: the previous target while it still runs (so that − / + add up), else the present pose."""
        if self._cmd is not None and now < self._cmd[1]:
            return list(self._cmd[0])
        return self._present5()

    def _send(self, target5, now):
        sync = SYNC_S if self._burst is None else 0.0     # a running burst has already made the bridge follow the sliders
        self._burst = (target5, now + sync, now + sync + BURST_S)
        self._cmd = (list(target5), now + sync + BURST_S + 3.0)
        if sync:
            self.node.publish_positions(self._present5() or target5)
        if not self.burst_timer.isActive():
            self.burst_timer.start(BURST_PERIOD_MS)

    def _burst_tick(self):
        now = time.monotonic()
        if self._burst is None or now > self._burst[2]:
            self._burst = None
            self.burst_timer.stop()
            return
        target, sync_until, _ = self._burst
        self.node.publish_positions((self._present5() or target) if now < sync_until else target)

    def _joint_limits(self):
        snap = self.model.snapshot(time.monotonic())
        return None if snap is None else [(lo, hi) for lo, hi, _ in self._limits(snap)]

    def _move_joint(self, i, value_deg):
        now = time.monotonic()
        base = self._base5(now)
        limits = self._joint_limits()
        if base is None or limits is None:
            return
        lo, hi = limits[i]
        value_deg = min(max(value_deg, lo), hi)
        target = list(base)
        target[i] = math.radians(value_deg)
        self._send(target, now)

    def _on_goto(self, i, value_deg):
        self._move_joint(i, value_deg)

    def _on_motion_requested(self, on):
        if on:
            answer = QtWidgets.QMessageBox.question(
                self, 'Enable motion', 'The real robot will follow the commands of this window and of rqt.\n\n'
                'Is the area around the arm clear, and is the arm inside the safe ranges (homing done)?',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
            if answer != QtWidgets.QMessageBox.Yes:
                return
        self._burst, self._cmd = None, None
        self.node.set_motion(on)

    def stop_control_timers(self):
        if self.control_card is not None:
            self.burst_timer.stop()

    def _on_stop(self):
        self._burst, self._cmd = None, None
        self.node.stop()

    def _refresh_control(self, snap, now):
        node = self.node
        age = now - node.bridge_status_time
        text = node.bridge_status if node.bridge_status and age < 3.0 else ''
        motion_on = 'motion=ON' in text
        fields = dict(part.split('=', 1) for part in text.split() if '=' in part)
        if not text:
            status, colour = 'arm_bridge: no status (is the real_robot_sliders launch running?)', theme.RED
        else:
            alarms = fields.get('alarms', '[]')
            detail = f"following {fields.get('following', 'none')}  ·  goal {fields.get('goal', '?')}"
            if alarms not in ('[]', ''):
                detail += f'  ·  ALARMS {alarms}'
            if motion_on:
                status, colour = f'Motion ON  ·  {detail}', theme.GREEN
            else:
                status, colour = 'Motion OFF (read only)', theme.ORANGE
            if alarms not in ('[]', ''):
                colour = theme.RED
        if node.reply and now - node.reply_time < 8.0:
            status += f'<br><span style="color:{theme.MUTED}">{node.reply[:110]}</span>'
        usable = snap is not None and node.joint_topic == 'joint_states' and all(
            name in snap.positions for name in URDF_JOINTS)
        self.control_card.refresh(status, colour, motion_on, known=bool(text))
        joints = self.joints
        joints.gripper_bar.set_state(node.gripper_pos)
        joints.suction_bar.set_state(node.suction_on)
        joints.gripper_bar.set_interactive(True)
        joints.suction_bar.set_interactive(True)
        self.tcp.set_pneumatics(node.gripper_pos, 'estimated opening, last command' if node.gripper_pos is not None
                                else 'no command yet', node.suction_on,
                                node.last_suction or 'no command yet', self.flash, now)
        joints.gripper_text.setText(node.last_gripper or 'no command yet')
        joints.suction_text.setText(node.last_suction or 'no command yet')
        for bar in self.joints.bars:
            bar.set_interactive(motion_on and usable and self.limit_preset == 'urdf')

    # ---- robot description (meshes are loaded off the GUI thread) -------------------------------------------------
    def load_description(self, xml):
        if xml == self.description:
            return
        self.node.get_logger().info(f'robot description received ({len(xml)} bytes), loading the meshes')
        self.description = xml
        self.view_data.status = 'Loading robot model from /robot_description …'

        def work():
            try:
                robot = UrdfRobot(xml)
                self.description_loaded.emit((xml, robot, load_link_meshes(robot)))
            except Exception as exc:    # a broken URDF must not take the monitor down
                self.node.get_logger().error(f'cannot use /robot_description: {exc!r}')

        threading.Thread(target=work, daemon=True).start()

    def _on_description_loaded(self, payload):
        xml, robot, meshes = payload
        if xml != self.description:
            return
        self.node.get_logger().info(f'robot model loaded: {len(meshes)} meshes')
        self.robot = robot
        self.view_data.meshes = meshes
        self.view_data.mesh_version += 1
        self.view_data.status = ''
        self.view_data.ground_z = robot.table_z(self.node.base_frame)
        if not robot.has_link(self.node.base_frame):
            self.node.get_logger().warn(f"base frame '{self.node.base_frame}' is not in the URDF")
        if self.node.tcp_from_gripper:
            self._use_gripper_tip(robot, meshes)

    def _use_gripper_tip(self, robot, meshes):
        """TCP = the lowest point of the gripper, measured on its URDF meshes (below the flange, on its axis)."""
        tip = tool_tip(robot, meshes, self.node.tcp_frame)
        if tip is None:
            self.node.get_logger().warn(f"no meshes below '{self.node.tcp_frame}': the TCP stays on the flange")
            return
        self.tip_offset = tip
        self.node.get_logger().info(f'gripper tip: {-tip[2]:.1f} mm below {self.node.tcp_frame} '
                                    f'(off axis by x {tip[0]:.1f}, y {tip[1]:.1f} mm, ignored)')
        params = replace(self.model.params, dz=self.base_dz + float(tip[2]))
        self.model.set_params(params)
        self.params_panel.set_params(params)

    # ---- periodic update -----------------------------------------------------------------------------------------
    def _urdf_tcp_label(self):
        if self.tip_offset is None:
            return self.node.tcp_frame
        return f'{self.node.tcp_frame}, tip {self.tip_offset[2]:.1f} mm'

    def _update_region(self):
        """Reachable region of the TCP, cut at the table: recomputed only when its inputs change."""
        data = self.view_data
        if not self.node.show_region or self.robot is None:
            data.region = None
            return
        limits = self.robot.limits()
        try:
            j1, j2, j3 = (limits[name] for name in URDF_JOINTS[:3])
        except KeyError:
            j1, j2, j3 = ((math.radians(lo), math.radians(hi)) for lo, hi in URDF_LIMITS_DEG[:3])
        params = self.model.params
        table = data.ground_z
        z_min = None if table is None else table + params.h + self.node.ground_margin
        key = (params, j1, j2, j3, z_min)
        if key == self._region_key:
            return
        self._region_key = key
        tris = domain_triangles(params, j2, j3, 3.0, z_min)
        data.region = RegionShape(boundary_loops(tris), radial_intervals(tris), j1) if len(tris) else None

    def _limits(self, snap):
        urdf = self.robot.limits() if self.robot is not None else {}
        if self.limit_preset == 'urdf':
            lows_highs = [tuple(math.degrees(v) for v in urdf[name]) if name in urdf else URDF_LIMITS_DEG[i]
                          for i, name in enumerate(URDF_JOINTS)]
        else:
            lows_highs = list(MANUAL_LIMITS_DEG)
        relative_limit = LIMIT_PRESETS[self.limit_preset][1] == J3_RELATIVE
        j1, j2, _, j4 = (math.degrees(v) for v in snap.j)
        j3 = math.degrees(snap.theta3) - (j2 if relative_limit else 0.0)
        return [(lo, hi, v) for (lo, hi), v in zip(lows_highs, (j1, j2, j3, j4))]

    def _badge(self, now):
        age = self.model.age(now)
        if self.model.frozen:
            return theme.ORANGE, 'FROZEN'
        if age is None or age > 1.0:
            return theme.RED, 'NO DATA'
        return theme.GREEN, f'LIVE {self.model.rate(now):.0f} Hz'

    def refresh(self):
        now = time.monotonic()
        colour, text = self._badge(now)
        self.badge.setText(f'<span style="color:{colour}">●&nbsp; {text}</span>')

        if self.description is None and now - self._last_resubscribe > 4.0:
            self._last_resubscribe = now
            self.node.get_logger().warn('no /robot_description yet: subscribing again')
            self.node.subscribe_description()
        snap = self.model.snapshot(now)
        if self.control_card is not None:
            self._refresh_control(snap, now)
        data = self.view_data
        data.params = self.model.params
        if snap is None:
            data.snap = None
            if self._view_signature != 'no data':
                self._view_signature = 'no data'
                self.side.update()
                self.top.update()
            return

        urdf_tcp = None
        poses = {}
        if self.robot is not None and self.robot.has_link(self.node.base_frame):
            poses = self.robot.link_poses(snap.positions, relative_to=self.node.base_frame)
            if self.node.tcp_frame in poses:
                flange = poses[self.node.tcp_frame]
                tip = np.zeros(3) if self.tip_offset is None else np.array([0.0, 0.0, self.tip_offset[2] / 1000.0])
                p = (flange[:3, :3] @ tip + flange[:3, 3]) * 1000.0      # the tip lies on the flange axis
                urdf_tcp = (p[0], p[1], p[2] + self.model.params.h)
        self._update_region()

        self.joints.refresh(snap, self.flash, now, self._limits(snap))
        self.tcp.refresh(snap, self.flash, now)
        self.matrix.refresh(snap, self.flash, now)
        pneumatics = None if not self.node.control else dict(
            gripper=self.node.gripper_pos, pulse=self.node.gripper_pulse, suction=self.node.suction_on,
            full_s=self.node.gripper_full_s)
        self.formulas.refresh(snap, self.model.params, self.model.j3_mode, self.flash, now, pneumatics)
        self.cross.refresh(snap, urdf_tcp, self._urdf_tcp_label(), self.node.tcp_topic)

        data.snap = snap
        data.poses = poses
        data.trail = self.model.trail_points()
        # Repaint the two OpenGL views only when something they show has changed (nothing to do while the robot rests).
        signature = (tuple(np.round(snap.vec, 3)), round(snap.positions.get('magician_joint_prismatic_l', 0.0), 5), data.mesh_version, len(data.trail), self.model.params, data.show_trail,
                     data.show_region, self._region_key, data.status)
        if signature != self._view_signature:
            self._view_signature = signature
            self.side.update()
            self.top.update()


def main(args=None):
    rclpy.init(args=args)

    surface = QtGui.QSurfaceFormat()
    surface.setDepthBufferSize(24)
    surface.setSamples(4)
    surface.setVersion(2, 1)
    surface.setProfile(QtGui.QSurfaceFormat.CompatibilityProfile)
    QtGui.QSurfaceFormat.setDefaultFormat(surface)

    # Qt takes its own arguments; ROS arguments (--ros-args ...) are left to rclpy.
    app = QtWidgets.QApplication([sys.argv[0]])
    app.setStyleSheet(theme.STYLE)
    # Ctrl+C / SIGTERM: leave the Qt loop through the normal path (the default would raise KeyboardInterrupt in whatever
    # slot happens to be running). The 100 ms timer below gives Python a chance to run the handler.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    settings = QtCore.QSettings('dobot_tools', 'fk_monitor')
    theme.set_mode(str(settings.value('mode', 'dark')))
    app.setStyleSheet(theme.STYLE)
    node = MonitorNode()
    holder = {}

    def build(geometry=None, description=None):
        window = MonitorWindow(node)
        holder['window'] = window
        window.theme_toggle_requested.connect(lambda: QtCore.QTimer.singleShot(0, switch_theme))
        if node.model.frozen:                       # the model keeps its state, the new button has to show it
            window.freeze_button.blockSignals(True)
            window.freeze_button.setChecked(True)
            window.freeze_button.setText('Resume')
            window.freeze_button.blockSignals(False)
        if description:
            window.load_description(description)
        if geometry is not None:
            window.setGeometry(geometry)
        else:
            screen = app.primaryScreen().availableGeometry()
            window.resize(min(1760, screen.width() - 40), min(980, screen.height() - 60))
        window.show()

    def switch_theme():
        old = holder['window']
        mode = 'light' if theme.MODE == 'dark' else 'dark'
        theme.set_mode(mode)
        settings.setValue('mode', mode)
        app.setStyleSheet(theme.STYLE)
        geometry, description = old.geometry(), old.description
        old.timer.stop()
        old.stop_control_timers()
        old.hide()
        old.deleteLater()
        build(geometry, description)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    # The ROS callbacks run in their own thread (it sleeps while nothing arrives); the GUI thread only paints.
    def spin_ros():
        try:
            executor.spin()
        except Exception:                       # Ctrl+C shuts the context down under the executor: not an error
            if rclpy.ok():
                raise

    spinner = threading.Thread(target=spin_ros, daemon=True)
    spinner.start()

    def watch_ros():
        # rclpy's signal handler only clears rclpy.ok(); it does not stop Qt, so quit here (Ctrl+C).
        if not rclpy.ok():
            app.quit()

    watcher = QtCore.QTimer()
    watcher.timeout.connect(watch_ros)
    watcher.start(100)

    build()
    code = app.exec_()

    if rclpy.ok():
        rclpy.shutdown()
    spinner.join(timeout=2.0)
    executor.shutdown()
    node.destroy_node()
    sys.exit(code)


if __name__ == '__main__':
    main()
