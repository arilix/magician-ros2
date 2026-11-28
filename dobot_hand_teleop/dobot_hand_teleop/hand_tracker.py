#!/usr/bin/env python3
"""Webcam + MediaPipe Hands -> hand/pose and hand/pinch, with a preview window.

Publishes (only while a hand is seen and tracking is not paused)
    hand/pose   geometry_msgs/PoseStamped  position = (nx, ny, nz): palm position in the control box, each in [-1, 1]
                                           (nx + = operator's right, ny + = up, nz + = towards the camera);
                                           orientation = rotation about z by the hand roll (rad, + = clockwise on screen)
    hand/pinch  std_msgs/Float32           thumb tip - index tip distance in palm lengths (~0.2 pinched, ~1 open)

Keys in the preview window:   c  put the control box on the present hand      space  pause / resume    q or Esc  quit

Needs MediaPipe and OpenCV, which live in their own virtual environment (see the README); the launch file starts this
node with that Python.
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32

from .hand_features import BoxCalibration, features, recentred, to_box

WINDOW = 'Dobot hand teleop'
GREEN, ORANGE, WHITE, GREY, RED = (110, 230, 120), (60, 170, 255), (240, 240, 240), (150, 150, 150), (90, 90, 255)


class HandTracker(Node):
    def __init__(self):
        super().__init__('hand_tracker')
        self.camera = int(self.declare_parameter('camera', 0).value)
        self.width = int(self.declare_parameter('width', 640).value)
        self.height = int(self.declare_parameter('height', 480).value)
        self.mirror = bool(self.declare_parameter('mirror', True).value)
        self.preview = bool(self.declare_parameter('preview', True).value)
        self.complexity = int(self.declare_parameter('model_complexity', 0).value)
        self.min_detection = float(self.declare_parameter('min_detection_confidence', 0.6).value)
        self.min_tracking = float(self.declare_parameter('min_tracking_confidence', 0.5).value)
        self.pinch_closed = float(self.declare_parameter('pinch_closed', 0.25).value)
        self.pinch_open = float(self.declare_parameter('pinch_open', 0.90).value)
        self.calib = BoxCalibration(
            u_c=float(self.declare_parameter('box_u', 0.5).value), v_c=float(self.declare_parameter('box_v', 0.5).value),
            size_c=float(self.declare_parameter('box_size', 0.20).value),
            half_u=float(self.declare_parameter('box_half_u', 0.22).value),
            half_v=float(self.declare_parameter('box_half_v', 0.22).value),
            size_range=float(self.declare_parameter('box_size_range', 0.45).value))
        self.paused = not bool(self.declare_parameter('start_active', True).value)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pose_pub = self.create_publisher(PoseStamped, 'hand/pose', qos)
        self.pinch_pub = self.create_publisher(Float32, 'hand/pinch', qos)

    # ---- setup ----------------------------------------------------------------------------------------------------
    def open(self):
        try:
            import cv2
            import mediapipe as mp
        except ImportError as exc:
            self.get_logger().fatal(
                f'{exc}. MediaPipe/OpenCV are not available in this Python ({sys.executable}). Run this node with the '
                'virtual environment described in the README (python:=~/python_env/dobot_handpose/bin/python).')
            raise SystemExit(1)
        self.cv2, self.mp = cv2, mp
        self.cap = cv2.VideoCapture(self.camera, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().fatal(f'cannot open the camera {self.camera} (parameter camera:=...)')
            raise SystemExit(1)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.hands = mp.solutions.hands.Hands(
            static_image_mode=False, max_num_hands=1, model_complexity=self.complexity,
            min_detection_confidence=self.min_detection, min_tracking_confidence=self.min_tracking)
        self.connections = list(mp.solutions.hands.HAND_CONNECTIONS)
        self.get_logger().info(
            f'camera {self.camera} open ({int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}); keys: c = centre the control box on your hand, '
            'space = pause/resume, q = quit')

    # ---- main loop ------------------------------------------------------------------------------------------------
    def run(self):
        cv2 = self.cv2
        fps, last = 0.0, time.perf_counter()
        while rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                self.get_logger().warn('no frame from the camera', throttle_duration_sec=2.0)
                time.sleep(0.05)
                continue
            if self.mirror:
                frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            result = self.hands.process(rgb)

            landmarks, feat, box = None, None, None
            if result.multi_hand_landmarks:
                landmarks = np.array([[p.x, p.y, p.z] for p in result.multi_hand_landmarks[0].landmark])
                try:
                    feat = features(landmarks, w, h)
                    box = to_box(feat, self.calib)
                except ValueError:
                    landmarks = feat = None
            if feat is not None and not self.paused:
                self._publish(box, feat)

            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(now - last, 1e-6)
            last = now
            if self.preview:
                self._draw(frame, landmarks, feat, box, fps)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('q'), 27):
                    break
                if key == ord(' '):
                    self.paused = not self.paused
                    self.get_logger().info('paused' if self.paused else 'resumed')
                elif key == ord('c') and feat is not None:
                    self.calib = recentred(feat, self.calib)
                    self.get_logger().info(f'control box centred on the hand (palm size {feat.size:.3f})')
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            rclpy.spin_once(self, timeout_sec=0.0)

    def _publish(self, box, feat):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'hand_box'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in box)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(feat.roll / 2.0), math.cos(feat.roll / 2.0)
        self.pose_pub.publish(msg)
        self.pinch_pub.publish(Float32(data=float(feat.pinch)))

    # ---- preview --------------------------------------------------------------------------------------------------
    def _draw(self, frame, landmarks, feat, box, fps):
        cv2 = self.cv2
        h, w = frame.shape[:2]
        c = self.calib
        x0, x1 = int((c.u_c - c.half_u) * w), int((c.u_c + c.half_u) * w)
        y0, y1 = int((c.v_c - c.half_v) * h), int((c.v_c + c.half_v) * h)
        cv2.rectangle(frame, (x0, y0), (x1, y1), WHITE if not self.paused else GREY, 1)
        cv2.line(frame, (int(c.u_c * w) - 8, int(c.v_c * h)), (int(c.u_c * w) + 8, int(c.v_c * h)), GREY, 1)
        cv2.line(frame, (int(c.u_c * w), int(c.v_c * h) - 8), (int(c.u_c * w), int(c.v_c * h) + 8), GREY, 1)

        if landmarks is not None:
            pts = [(int(p[0] * w), int(p[1] * h)) for p in landmarks]
            for a, b in self.connections:
                cv2.line(frame, pts[a], pts[b], GREEN if not self.paused else GREY, 2)
            for p in pts:
                cv2.circle(frame, p, 3, WHITE, -1)
            closed = feat.pinch <= self.pinch_closed
            colour = GREEN if closed else ORANGE
            cv2.line(frame, pts[4], pts[8], colour, 3)
            cv2.circle(frame, pts[4], 8, colour, 2)
            cv2.circle(frame, pts[8], 8, colour, 2)
            cx, cy = int(feat.u * w), int(feat.v * h)
            cv2.circle(frame, (cx, cy), 6, WHITE, 2)

        lines = []
        if self.paused:
            lines.append(('PAUSED  (space = resume)', RED))
        elif feat is None:
            lines.append(('NO HAND: the arm holds its pose', ORANGE))
        else:
            opening = max(0.0, min(1.0, (feat.pinch - self.pinch_closed) / (self.pinch_open - self.pinch_closed)))
            lines.append(('TRACKING', GREEN))
            lines.append((f'box  x {box[0]:+.2f}  y {box[1]:+.2f}  z {box[2]:+.2f}   roll {math.degrees(feat.roll):+.0f} deg', WHITE))
            lines.append((f'pinch {feat.pinch:.2f}  ->  gripper {"CLOSED" if opening < 0.05 else "OPEN" if opening > 0.95 else f"{opening * 100:.0f}% open"}',
                          GREEN if opening < 0.05 else ORANGE))
            if any(abs(v) >= 1.0 for v in box):
                lines.append(('at the edge of the control box', ORANGE))
        for i, (text, colour) in enumerate(lines):
            cv2.putText(frame, text, (10, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
            cv2.putText(frame, text, (10, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1)
        cv2.putText(frame, f'{fps:.0f} fps   c: centre box   space: pause   q: quit', (10, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(frame, f'{fps:.0f} fps   c: centre box   space: pause   q: quit', (10, h - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1)
        cv2.imshow(WINDOW, frame)

    def close(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        if hasattr(self, 'hands'):
            self.hands.close()
        if self.preview and hasattr(self, 'cv2'):
            self.cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = HandTracker()
    try:
        node.open()
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
