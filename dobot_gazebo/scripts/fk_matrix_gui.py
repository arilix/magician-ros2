#!/usr/bin/env python3
"""Window showing the forward-kinematics matrix T (base_frame -> end_effector_frame).

The matrix is computed here from the joint angles, not read from TF:
  * the kinematic chain (joint origins, axes, mimic rules) comes from the URDF on /robot_description,
  * the joint angles come from /joint_states.
It therefore works for the simulation and for the real robot alike, as long as both frames exist in the URDF.

T is a 4x4 homogeneous transform: the upper-left 3x3 block is the orientation, the right column is the
position in metres, the bottom row is always 0 0 0 1.
"""
import sys
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROTATING = ('revolute', 'continuous')


class KinematicsError(Exception):
    pass


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def _rotation_rpy(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def _rotation_axis(axis, angle):
    """Rodrigues' formula."""
    x, y, z = axis / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def _homogeneous(rotation=None, position=None):
    t = np.eye(4)
    if rotation is not None:
        t[:3, :3] = rotation
    if position is not None:
        t[:3, 3] = position
    return t


class ForwardKinematics:
    """Product of the joint transforms along the URDF chain base_frame -> end_effector_frame."""

    def __init__(self, urdf_xml, base_frame, end_effector_frame):
        robot = ET.fromstring(urdf_xml)
        self.joints = {}
        by_child = {}
        for joint in robot.findall('joint'):
            origin = joint.find('origin')
            xyz = _floats(origin.get('xyz') if origin is not None else None, [0, 0, 0])
            rpy = _floats(origin.get('rpy') if origin is not None else None, [0, 0, 0])
            axis = joint.find('axis')
            mimic = joint.find('mimic')
            info = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'child': joint.find('child').get('link'),
                'origin': _homogeneous(_rotation_rpy(*rpy), xyz),
                'axis': _floats(axis.get('xyz') if axis is not None else None, [1, 0, 0]),
                'mimic': None if mimic is None else (
                    mimic.get('joint'),
                    float(mimic.get('multiplier', 1.0)),
                    float(mimic.get('offset', 0.0))),
            }
            self.joints[info['name']] = info
            by_child[info['child']] = info

        chain = []
        link = end_effector_frame
        while link != base_frame:
            if link not in by_child:
                raise KinematicsError(
                    f"'{end_effector_frame}' is not a descendant of '{base_frame}' in the URDF")
            chain.append(by_child[link])
            link = by_child[link]['parent']
        self.chain = chain[::-1]

    def _position(self, name, positions):
        joint = self.joints[name]
        if joint['mimic'] is not None:
            master, multiplier, offset = joint['mimic']
            return multiplier * self._position(master, positions) + offset
        return positions[name]  # KeyError -> joint not received yet

    def moving_joints(self):
        """Joints (after resolving mimics to their masters) that the matrix depends on."""
        names = []
        for joint in self.chain:
            if joint['type'] in ROTATING + ('prismatic',):
                name = joint['name']
                while self.joints[name]['mimic'] is not None:
                    name = self.joints[name]['mimic'][0]
                if name not in names:
                    names.append(name)
        return names

    def matrix(self, positions):
        t = np.eye(4)
        for joint in self.chain:
            t = t @ joint['origin']
            if joint['type'] in ROTATING:
                t = t @ _homogeneous(rotation=_rotation_axis(
                    joint['axis'], self._position(joint['name'], positions)))
            elif joint['type'] == 'prismatic':
                axis = joint['axis'] / np.linalg.norm(joint['axis'])
                t = t @ _homogeneous(position=axis * self._position(joint['name'], positions))
        return t


class FkNode(Node):
    def __init__(self):
        super().__init__('fk_matrix_gui')
        self.base_frame = self.declare_parameter('base_frame', 'magician_base_link').value
        self.end_effector_frame = self.declare_parameter(
            'end_effector_frame', 'magician_link_gripper_core').value
        self.positions = {}
        self.kinematics = None
        self.error = 'Waiting for /robot_description ...'

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, 'robot_description', self._on_description, latched)
        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)

    def _on_description(self, msg):
        try:
            self.kinematics = ForwardKinematics(msg.data, self.base_frame, self.end_effector_frame)
            self.error = ''
        except (KinematicsError, ET.ParseError) as exc:
            self.kinematics = None
            self.error = str(exc)

    def _on_joint_states(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def current_matrix(self):
        """Returns (matrix or None, status text)."""
        if self.kinematics is None:
            return None, self.error
        missing = [j for j in self.kinematics.moving_joints() if j not in self.positions]
        if missing:
            return None, 'Waiting for /joint_states of: ' + ', '.join(missing)
        return self.kinematics.matrix(self.positions), ''


class FkWindow(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('Forward Kinematics')

        mono = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        mono.setPointSize(20)

        title = QtWidgets.QLabel(f'T   {node.base_frame}  →  {node.end_effector_frame}')
        title.setAlignment(QtCore.Qt.AlignCenter)
        title.setStyleSheet('font-weight: bold;')

        # The left/right borders of this frame draw the matrix brackets.
        brackets = QtWidgets.QFrame()
        brackets.setObjectName('matrix')
        # (border-left/right shorthands alone are not drawn by Qt; style, colour and widths must be explicit.)
        brackets.setStyleSheet(
            'QFrame#matrix { border-style: solid; border-color: palette(text); border-width: 0px 3px 0px 3px; }')
        grid = QtWidgets.QGridLayout(brackets)
        grid.setContentsMargins(14, 6, 14, 6)
        grid.setHorizontalSpacing(26)
        self.cells = []
        for row in range(4):
            cells_row = []
            for col in range(4):
                label = QtWidgets.QLabel('—')
                label.setFont(mono)
                label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                label.setMinimumWidth(110)
                if col == 3 and row < 3:  # position column
                    f = QtGui.QFont(mono)
                    f.setBold(True)
                    label.setFont(f)
                grid.addWidget(label, row, col)
                cells_row.append(label)
            self.cells.append(cells_row)

        note = QtWidgets.QLabel('3×3 kiri-atas = orientasi   |   kolom kanan (tebal) = posisi [m]')
        note.setAlignment(QtCore.Qt.AlignCenter)
        self.status = QtWidgets.QLabel('')
        self.status.setAlignment(QtCore.Qt.AlignCenter)
        self.status.setStyleSheet('color: #b00020;')

        # Centre the bracketed matrix so the frame hugs the numbers instead of spanning the window.
        centred = QtWidgets.QHBoxLayout()
        centred.addStretch(1)
        centred.addWidget(brackets)
        centred.addStretch(1)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(title)
        layout.addLayout(centred)
        layout.addWidget(note)
        layout.addWidget(self.status)

        self.refresh_timer = QtCore.QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh)
        self.refresh_timer.start(33)

    def refresh(self):
        matrix, status = self.node.current_matrix()
        self.status.setText(status)
        for row in range(4):
            for col in range(4):
                text = '—' if matrix is None else f'{round(matrix[row, col], 4) + 0.0:+.4f}'
                self.cells[row][col].setText(text)


def main():
    rclpy.init(args=sys.argv)
    # Qt takes its own arguments; ROS arguments (--ros-args ...) are left to rclpy.
    app = QtWidgets.QApplication([sys.argv[0]])
    node = FkNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def pump_ros():
        # rclpy's signal handler only clears rclpy.ok(); it does not stop Qt, so quit here (Ctrl+C).
        if not rclpy.ok():
            app.quit()
            return
        executor.spin_once(timeout_sec=0)

    pump = QtCore.QTimer()
    pump.timeout.connect(pump_ros)
    pump.start(2)

    window = FkWindow(node)
    window.show()
    code = app.exec_()

    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():  # already shut down when we got here through Ctrl+C
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
