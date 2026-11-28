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

from . import theme
from .gl_view import SIDE, TOP, RegionShape, RobotView, ViewData
from .kinematics import ArmParams, J3_ABSOLUTE, J3_RELATIVE
from .model import LIMIT_PRESETS, MANUAL_LIMITS_DEG, URDF_LIMITS_DEG, MonitorModel
from .workspace import boundary_loops, domain_triangles, radial_intervals
from .urdf_robot import UrdfRobot, load_link_meshes, tool_tip
from .widgets import CrossCheckCard, FormulasCard, JointsCard, MatrixCard, ParamsPanel, TcpCard

URDF_JOINTS = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4')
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
        self.model = MonitorModel(params, j3_mode if j3_mode in (J3_RELATIVE, J3_ABSOLUTE) else J3_RELATIVE,
                                  units if units in ('rad', 'deg') else 'rad')
        self.model.joint_names = [n.strip() for n in names.split(',') if n.strip()]
        self.initial_names = names
        self.on_description = lambda xml: None
        self._topic_subs = []
        self._last_processed = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        # Best effort so a read-only monitor can never slow a publisher down; deep enough to ride out a slow frame.
        self._stream_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, 'robot_description', lambda msg: self.on_description(msg.data), latched)
        self.subscribe(self.joint_topic, self.tcp_topic)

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


class ViewFrame(QtWidgets.QFrame):
    def __init__(self, view):
        super().__init__()
        self.setObjectName('card')
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        layout.addWidget(view)


class MonitorWindow(QtWidgets.QWidget):
    description_loaded = QtCore.pyqtSignal(object)

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.model = node.model
        self.robot = None
        self.description = None
        self.limit_preset = 'urdf'
        self.tip_offset = None                  # (x, y, z) mm of the gripper tip in the TCP frame, when measured
        self.base_dz = self.model.params.dz
        self._region_key = None
        self._view_signature = None
        self.flash = theme.Flash()
        self.view_data = ViewData()
        self.view_data.params = self.model.params
        self.setWindowTitle('Dobot Magician · Forward Kinematics')

        # header
        title = QtWidgets.QLabel('Dobot Magician  ·  Forward Kinematics')
        title.setStyleSheet('font-size:19pt; font-weight:700;')
        subtitle = QtWidgets.QLabel('Read-only monitor: it only reads topics and never sends commands to the robot '
                                    '— safe to run together with the Control Panel.')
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
                                 'border-radius:10px; padding:9px 16px; font-weight:700; font-size:11pt;')
        self.freeze_button = QtWidgets.QPushButton('Freeze')
        self.freeze_button.setCheckable(True)
        self.freeze_button.toggled.connect(self._on_freeze)
        reference_button = QtWidgets.QPushButton('Set reference')
        reference_button.clicked.connect(self.model.set_reference)
        header = QtWidgets.QHBoxLayout()
        header.addLayout(heading, 1)
        for widget in (self.badge, self.freeze_button, reference_button):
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

        left, middle, right = QtWidgets.QVBoxLayout(), QtWidgets.QVBoxLayout(), QtWidgets.QVBoxLayout()
        for card in (self.joints, self.tcp, self.matrix):
            left.addWidget(card)
        left.addStretch(1)
        middle.addWidget(self.formulas, 1)
        middle.addWidget(self.cross)
        right.addWidget(ViewFrame(self.side), 4)
        right.addWidget(ViewFrame(self.top), 6)
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(12)
        body.addLayout(left, 5)
        body.addLayout(middle, 5)
        body.addLayout(right, 6)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(10)
        layout.addLayout(header)
        layout.addLayout(body, 1)
        layout.addWidget(self.params_panel)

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
        self.description_loaded.connect(self._on_description_loaded)
        node.on_description = self.load_description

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

    # ---- robot description (meshes are loaded off the GUI thread) -------------------------------------------------
    def load_description(self, xml):
        if xml == self.description:
            return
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
        self.badge.setText(f'<span style="color:{colour}">●</span>&nbsp; <span style="color:{colour}">{text}</span>')

        snap = self.model.snapshot(now)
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
        self.formulas.refresh(snap, self.model.params, self.model.j3_mode, self.flash, now)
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
    node = MonitorNode()
    window = MonitorWindow(node)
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

    screen = app.primaryScreen().availableGeometry()
    window.resize(min(1760, screen.width() - 40), min(980, screen.height() - 60))
    window.show()
    code = app.exec_()

    if rclpy.ok():
        rclpy.shutdown()
    spinner.join(timeout=2.0)
    executor.shutdown()
    node.destroy_node()
    sys.exit(code)


if __name__ == '__main__':
    main()
