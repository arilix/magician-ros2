#!/usr/bin/env python3
"""A fake of the real stack for testing arm_bridge without the robot: /joint_states, /dobot_alarms and /PTP_action.

    python3 fake_dobot.py --ros-args -p initial:="[0.0, 30.0, 50.0, 0.0]" -p alarms:="[]"

`initial` is theta1, theta2, theta3 (absolute), theta4 in degrees. The PTP action moves in a straight line in joint space at
velocity_ratio * 140 deg/s like MOVJ_ANGLE (all joints arrive together), publishes feedback and a result, and honours cancel.
It also serves /dobot_gripper_service (logged as "GRIPPER open|close"). Every goal received is logged as 'GOAL <theta1..4> ratio=<r>' so that a test can read the log.
"""
import math
import time

import rclpy
from dobot_msgs.action import PointToPoint
from dobot_msgs.msg import DobotAlarmCodes
from dobot_msgs.srv import GripperControl, GripperMove, SuctionCupControl
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES = ['magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4', 'magician_joint_prismatic_l']


class FakeDobot(Node):
    def __init__(self):
        super().__init__('fake_dobot')
        self.theta = [float(v) for v in self.declare_parameter('initial', [0.0, 30.0, 50.0, 0.0]).value]
        self.alarms = [int(v) for v in self.declare_parameter('alarms', [0]).value if int(v) != 0]
        self.reject = bool(self.declare_parameter('reject', False).value)
        self.target = None
        self.grip = float(self.declare_parameter('grip_initial', 0.0).value)       # jaw joint [m]: 0 closed, 0.0135 open
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.alarm_pub = self.create_publisher(DobotAlarmCodes, 'dobot_alarms', 10)
        self.create_timer(0.05, self._publish_joints)
        self.create_timer(0.1, self._publish_alarms)
        self.create_timer(0.1, self._read_params)
        self.create_service(GripperControl, 'dobot_gripper_service', self._gripper, callback_group=ReentrantCallbackGroup())
        self.create_service(GripperMove, 'dobot_gripper_move_service', self._gripper_move,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(SuctionCupControl, 'dobot_suction_cup_service', self._suction,
                            callback_group=ReentrantCallbackGroup())
        self.server = ActionServer(self, PointToPoint, 'PTP_action', execute_callback=self._execute,
                                   goal_callback=self._goal, cancel_callback=lambda h: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def _read_params(self):
        self.alarms = [int(v) for v in self.get_parameter('alarms').value if int(v) != 0]
        self.reject = bool(self.get_parameter('reject').value)

    def _publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        t = [math.radians(v) for v in self.theta]
        msg.position = [t[0], t[1], t[2] - t[1], t[3], self.grip]
        self.joint_pub.publish(msg)

    def _publish_alarms(self):
        msg = DobotAlarmCodes()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.alarms_list = list(self.alarms)
        self.alarm_pub.publish(msg)

    def _gripper(self, request, response):
        self.get_logger().info(f'GRIPPER {request.gripper_state} keep_compressor={request.keep_compressor_running}')
        time.sleep(0.5)                                   # like the real service
        self.grip = 0.0135 if request.gripper_state == 'open' else 0.0
        response.success, response.message = True, 'Gripper state has been changed'
        return response

    def _gripper_move(self, request, response):
        # partial stroke like the real gripper_server: the jaws travel for duration_s out of a full stroke of 0.5 s
        self.get_logger().info(f'GRIPPER_MOVE {request.direction} {request.duration_s:.2f} s')
        time.sleep(min(max(request.duration_s, 0.02), 1.0))
        step = min(max(request.duration_s, 0.02), 1.0) / 0.5 * 0.0135
        self.grip = min(0.0135, max(0.0, self.grip + (step if request.direction == 'open' else -step)))
        response.success, response.message = True, f'{request.direction} for {request.duration_s:.2f} s'
        return response

    def _suction(self, request, response):
        self.get_logger().info(f'SUCTION {"ON" if request.enable_suction else "OFF"}')
        response.success, response.message = True, 'Suction cup state has been changed'
        return response

    def _goal(self, request):
        if self.reject or self.alarms:
            self.get_logger().warn('REJECT')
            return GoalResponse.REJECT
        self.get_logger().info('GOAL ' + ' '.join(f'{v:.2f}' for v in request.target_pose)
                               + f' ratio={request.velocity_ratio:.2f} motion_type={request.motion_type}')
        return GoalResponse.ACCEPT

    def _execute(self, handle):
        goal = handle.request
        start, target = list(self.theta), [float(v) for v in goal.target_pose]
        total = max(abs(b - a) for a, b in zip(start, target))
        duration = max(0.05, total / (goal.velocity_ratio * 140.0))
        t0 = time.monotonic()
        result = PointToPoint.Result()
        while True:
            s = min(1.0, (time.monotonic() - t0) / duration)
            self.theta = [a + s * (b - a) for a, b in zip(start, target)]
            if handle.is_cancel_requested:
                handle.canceled()
                self.get_logger().info('CANCELED')
                result.achieved_pose = list(self.theta)
                return result
            if s >= 1.0:
                break
            feedback = PointToPoint.Feedback()
            feedback.current_pose = list(self.theta)
            handle.publish_feedback(feedback)
            time.sleep(0.02)
        handle.succeed()
        self.get_logger().info('DONE')
        result.achieved_pose = list(self.theta)
        return result


def main():
    rclpy.init()
    node = FakeDobot()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
