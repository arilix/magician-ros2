#!/usr/bin/env python3
"""Hand pose -> joint trajectory for the Dobot Magician.

Subscribes to
    hand/pose   geometry_msgs/PoseStamped  position = (nx, ny, nz) of the palm in the control box, each in [-1, 1];
                                           orientation = rotation about z by the hand roll (rad)
    hand/pinch  std_msgs/Float32           thumb-tip to index-tip distance in palm lengths (gripper)
    joint_states, robot_description        the robot's pose and URDF (joint limits, gripper tip, table height)
and publishes
    /arm_controller/joint_trajectory       one short trajectory point per control step (30 Hz)
    teleop/tip_target                      the commanded gripper tip (PoseStamped, base frame), for debugging

While no hand message arrives (hand lost, or tracking paused) nothing is published and the arm holds its pose.
The mapping, the workspace limits and the smoothing are in teleop_logic.py (see its docstring).
"""
import os

for _variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):    # tiny numpy operations: no BLAS threads
    os.environ.setdefault(_variable, '1')

import math  # noqa: E402
import time  # noqa: E402
import xml.etree.ElementTree as ET
from dataclasses import fields

import rclpy
from dobot_visualization_tools_v2.kinematics import ArmParams
from dobot_visualization_tools_v2.urdf_robot import UrdfRobot, load_link_meshes, tool_tip
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ik import JointLimits, Region
from .teleop_logic import HandTeleop, TeleopConfig

JOINTS = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4', 'magician_joint_prismatic_l')


class TeleopController(Node):
    def __init__(self):
        super().__init__('teleop_controller')
        self.rate = float(self.declare_parameter('rate', 30.0).value)
        self.horizon = float(self.declare_parameter('horizon', 0.10).value)         # s: each point is reached in this time
        self.hand_timeout = float(self.declare_parameter('hand_timeout', 0.40).value)
        self.base_frame = self.declare_parameter('base_frame', 'magician_base_link').value
        self.tool_frame = self.declare_parameter('tool_frame', 'magician_link_gripper_core').value
        defaults = TeleopConfig()
        values = {}
        for f in fields(TeleopConfig):
            if f.name == 'yaw_limit':
                continue                    # given in degrees below
            values[f.name] = float(self.declare_parameter(f.name, getattr(defaults, f.name)).value)
        # angles are easier to give in degrees
        values['yaw_limit'] = math.radians(float(self.declare_parameter('yaw_limit_deg', math.degrees(defaults.yaw_limit)).value))
        self.config = TeleopConfig(**values)

        self.teleop = None
        self.joints = {}
        self.pose = None            # latest (nx, ny, nz, roll)
        self.pinch = 1.0
        self.last_pose_time = None
        self.hand_present = False
        self.synced = False
        self.last_tick = time.monotonic()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        stream = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, 'robot_description', self._on_description, latched)
        # raw: the simulation publishes joint_states at 1 kHz; decoding them all would cost a third of a core
        self.create_subscription(JointState, 'joint_states', self._on_joint_states,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        self._last_joint_decode = 0.0
        self.create_subscription(PoseStamped, 'hand/pose', self._on_pose, stream)
        self.create_subscription(Float32, 'hand/pinch', self._on_pinch, stream)
        self.command_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.target_pub = self.create_publisher(PoseStamped, 'teleop/tip_target', 10)
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info('waiting for /robot_description and /joint_states ...')

    # ---- inputs ---------------------------------------------------------------------------------------------------
    def _on_description(self, msg):
        if self.teleop is not None:
            return
        try:
            robot = UrdfRobot(msg.data)
            urdf_limits = robot.limits()
            limits = JointLimits(*(urdf_limits[name] for name in JOINTS[:4]))
            tool = robot.descendants(self.tool_frame)
            tip = tool_tip(robot, load_link_meshes(robot, links=tool), self.tool_frame)
            table = robot.table_z(self.base_frame)
            if tip is None or table is None:
                raise ValueError(f"no gripper meshes below '{self.tool_frame}' or no table below '{self.base_frame}'")
            params = ArmParams(dz=float(tip[2]))
            table_z = table / 1000.0
            region = Region(params, limits, z_min=(table_z + self.config.height_min) * 1000.0)
        except (ET.ParseError, KeyError, ValueError) as exc:
            self.get_logger().error(f'cannot set up the teleoperation from /robot_description: {exc!r}')
            return
        self.teleop = HandTeleop(params, limits, region, table_z, self.config)
        self.get_logger().info(
            f'gripper tip {-tip[2]:.1f} mm below {self.tool_frame}; table at z = {table:.1f} mm; '
            f'the tip is kept at least {self.config.height_min * 1000:.1f} mm above it')

    def _on_joint_states(self, data):
        now = time.monotonic()
        if now - self._last_joint_decode < 0.1:                  # 10 Hz is plenty: only used to start from the robot's pose
            return
        self._last_joint_decode = now
        msg = deserialize_message(data, JointState)
        self.joints.update(zip(msg.name, msg.position))
        if self.teleop is not None and not self.synced and all(j in self.joints for j in JOINTS):
            self._sync()

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.pose = (p.x, p.y, p.z, 2.0 * math.atan2(q.z, q.w))
        self.last_pose_time = time.monotonic()

    def _on_pinch(self, msg):
        self.pinch = float(msg.data)

    def _sync(self):
        """Start from the robot's present joints, so nothing jumps when the hand appears."""
        j = self.joints
        self.teleop.reset(j[JOINTS[0]], j[JOINTS[1]], j[JOINTS[2]], j[JOINTS[3]], j[JOINTS[4]])
        self.synced = True

    # ---- control step ---------------------------------------------------------------------------------------------
    def _tick(self):
        now = time.monotonic()
        dt = max(0.005, min(0.1, now - self.last_tick))
        self.last_tick = now
        if self.teleop is None or self.last_pose_time is None:
            return
        if now - self.last_pose_time > self.hand_timeout:
            if self.hand_present:
                self.hand_present = False
                self.get_logger().info('hand lost: the arm holds its pose')
            return
        if not self.hand_present:
            self.hand_present = True
            if all(j in self.joints for j in JOINTS):
                self._sync()
            self.get_logger().info('hand found: teleoperation active')
        nx, ny, nz, roll = self.pose
        self.teleop.set_hand(nx, ny, nz, roll, self.pinch)
        command = self.teleop.step(dt)
        if not command.reachable:
            self.get_logger().warn('target not reachable: repeating the previous joints', throttle_duration_sec=2.0)

        msg = JointTrajectory()
        msg.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in command.joints]
        point.time_from_start = Duration(sec=int(self.horizon), nanosec=int((self.horizon % 1.0) * 1e9))
        msg.points = [point]
        self.command_pub.publish(msg)

        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = self.base_frame
        target.pose.position.x, target.pose.position.y, target.pose.position.z = command.tip
        target.pose.orientation.z, target.pose.orientation.w = math.sin(command.yaw / 2.0), math.cos(command.yaw / 2.0)
        self.target_pub.publish(target)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
