#!/usr/bin/env python3
"""Publishes the reachable region of the TCP as a translucent green solid for RViz.

Add a *Marker* display on /dobot_reachable_region (Durability: Transient Local) to see it; the launch files
`visualization_v2.launch.py` / `visualization_v3.launch.py` do that for you. The joint limits are read from
/robot_description (the same limits the simulation / driver enforce).

Two modes:
  * default (v2): the region of the TCP point given by the parameters dx, dz (the flange by default);
  * `tip_from_urdf` + `clip_to_ground` (v3): the TCP is the lowest point of the gripper, measured on its URDF meshes,
    and the region is cut at the table plane, so it contains only positions where the whole gripper is above the table.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import replace

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker

from .kinematics import ArmParams
from .urdf_robot import UrdfRobot, load_link_meshes, tool_tip
from .workspace import folds, region_triangles

DEFAULT_LIMITS_DEG = ((-125.0, 125.0), (-5.0, 90.0), (-15.0, 70.0))      # J1, J2, J3 (relative), as in the URDF


class ReachableRegion(Node):
    def __init__(self):
        super().__init__('dobot_reachable_region')
        self.frame_id = self.declare_parameter('frame_id', 'magician_base_link').value
        topic = self.declare_parameter('topic', 'dobot_reachable_region').value
        self.rgba = list(self.declare_parameter('rgba', [0.20, 1.00, 0.35, 0.28]).value)
        self.joint_names = list(self.declare_parameter(
            'joint_names', ['magician_joint_1', 'magician_joint_2', 'magician_joint_3']).value)
        self.base_params = ArmParams(*(float(self.declare_parameter(name, getattr(ArmParams(), name)).value)
                                       for name in ('l1', 'l2', 'h', 'dx', 'dz')))
        self.step_deg = float(self.declare_parameter('angle_step_deg', 3.0).value)
        self.ring_step_deg = float(self.declare_parameter('ring_step_deg', 5.0).value)
        self.tip_from_urdf = bool(self.declare_parameter('tip_from_urdf', False).value)
        self.clip_to_ground = bool(self.declare_parameter('clip_to_ground', False).value)
        self.tool_frame = self.declare_parameter('tool_frame', 'magician_link_gripper_core').value
        self.ground_margin = float(self.declare_parameter('ground_margin_mm', 0.0).value)

        self.limits = tuple((math.radians(lo), math.radians(hi)) for lo, hi in DEFAULT_LIMITS_DEG)
        self.params = self.base_params
        self.z_min = None
        self.marker = None
        self.subscribers_seen = 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(Marker, topic, latched)
        self.create_subscription(String, 'robot_description', self._on_description, latched)
        self.create_timer(0.5, self._republish_for_new_subscribers)
        if not (self.tip_from_urdf or self.clip_to_ground):      # nothing to wait for
            self._rebuild()

    def _on_description(self, msg):
        try:
            robot = UrdfRobot(msg.data)
            limits = robot.limits()
            new_limits = tuple(limits[name] for name in self.joint_names)
        except (ET.ParseError, KeyError) as exc:
            self.get_logger().warn(f'keeping the default joint limits ({exc!r})')
            if self.marker is None:
                self._rebuild()
            return

        params, z_min = self.base_params, None
        if self.tip_from_urdf:
            tool = robot.descendants(self.tool_frame) if robot.has_link(self.tool_frame) else []
            tip = tool_tip(robot, load_link_meshes(robot, links=tool), self.tool_frame) if tool else None
            if tip is None:
                self.get_logger().warn(f"no meshes found for the tool below '{self.tool_frame}': TCP stays on the flange")
            else:
                params = replace(params, dz=params.dz + float(tip[2]))
                self.get_logger().info(f'gripper tip: {-tip[2]:.1f} mm below {self.tool_frame} '
                                       f'(off axis by x {tip[0]:.1f}, y {tip[1]:.1f} mm, ignored)')
        if self.clip_to_ground:
            table = robot.table_z(self.frame_id)
            if table is None:
                self.get_logger().warn(f"cannot find the table below '{self.frame_id}': region is not cut")
            else:
                z_min = table + params.h + self.ground_margin
                self.get_logger().info(f'table plane at z = {table:.1f} mm in {self.frame_id}')

        unchanged = (self.marker is not None and np.allclose(new_limits, self.limits, atol=1e-9)
                     and params == self.params and z_min == self.z_min)
        if not unchanged:
            self.limits, self.params, self.z_min = new_limits, params, z_min
            self._rebuild()

    def _rebuild(self):
        j1, j2, j3 = self.limits
        if folds(j3):
            self.get_logger().warn('|J3| reaches 90 deg: the boundary of the region may be inaccurate')
        triangles = region_triangles(self.params, j1, j2, j3, self.step_deg, self.ring_step_deg, self.z_min)

        marker = Marker()
        marker.header.frame_id = self.frame_id            # stamp 0: always drawn with the latest TF
        marker.ns = 'reachable_region'
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
        marker.color = ColorRGBA(r=self.rgba[0], g=self.rgba[1], b=self.rgba[2], a=self.rgba[3])
        marker.frame_locked = True
        marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in triangles.reshape(-1, 3)]
        self.marker = marker
        self.publisher.publish(marker)
        cut = '' if self.z_min is None else f', cut at the table z >= {self.z_min:.1f} mm'
        self.get_logger().info(
            f'reachable region of the TCP (dx {self.params.dx:.1f}, dz {self.params.dz:.1f} mm{cut}): '
            f'J1 {math.degrees(j1[0]):.0f}..{math.degrees(j1[1]):.0f}, '
            f'J2 {math.degrees(j2[0]):.0f}..{math.degrees(j2[1]):.0f}, '
            f'J3 {math.degrees(j3[0]):.0f}..{math.degrees(j3[1]):.0f} deg -> {len(triangles)} triangles '
            f'in frame {self.frame_id}')

    def _republish_for_new_subscribers(self):
        """A Marker display created later with Volatile durability would otherwise never see the latched message."""
        count = self.publisher.get_subscription_count()
        if count > self.subscribers_seen and self.marker is not None:
            self.publisher.publish(self.marker)
        self.subscribers_seen = count


def main(args=None):
    rclpy.init(args=args)
    node = ReachableRegion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):      # Ctrl+C: rclpy shuts the context down first
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
