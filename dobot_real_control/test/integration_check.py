#!/usr/bin/env python3
"""End-to-end check of arm_bridge against a FAKE robot (no hardware), in an isolated ROS domain.

    cd ~/Projects/magician_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
    python3 dobot_real_control/test/integration_check.py

It starts robot_state_publisher (real xacro), fake_dobot.py and arm_bridge, then plays what rqt_joint_trajectory_controller
does (the same discovery functions, commands at 10 Hz) and checks what reaches the PTP action. Exit code 0 = all passed.
"""
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
os.environ.update(ROS_DOMAIN_ID=os.environ.get('CHECK_DOMAIN', '77'), ROS_LOCALHOST_ONLY='1')

import rclpy  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402
from control_msgs.msg import JointTrajectoryControllerState  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

JOINTS = ['magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4']
rad = math.radians
FLOOR_Z = -131.305 + 15.0
results = []


def check(name, condition, detail=''):
    results.append(bool(condition))
    print(f"[{'PASS' if condition else 'FAIL'}] {name}" + (f'  ({detail})' if detail else ''), flush=True)


class Operator(Node):
    """Plays rqt: reads controller_state, repeats a command at 10 Hz, calls the bridge services."""

    def __init__(self):
        super().__init__('operator')
        self.state = None
        self.status = None
        self.command = None
        self.grip = None                                # gripper slider [m]; None: follows the jaws like an untouched slider
        self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state',
                                 lambda m: setattr(self, 'state', list(m.feedback.positions)), 1)
        self.create_subscription(String, '/arm_bridge/status', lambda m: setattr(self, 'status', m.data), 1)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
        self.enable_client = self.create_client(SetBool, '/arm_bridge/enable')
        self.stop_client = self.create_client(Trigger, '/arm_bridge/stop')
        self.create_timer(0.1, self._send)

    def _send(self):
        if self.command is None or self.state is None:
            return
        msg = JointTrajectory()
        msg.joint_names = JOINTS + ['magician_joint_prismatic_l']
        point = JointTrajectoryPoint()
        point.positions = list(self.command[:4]) + [self.state[4] if self.grip is None else self.grip]
        delta = max(abs(c - s) for c, s in zip(self.command[:4], self.state))
        seconds = max(delta / 1.0, 0.5)                 # URDF velocity limit 1 rad/s, minimum duration 0.5 s, like rqt
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        msg.points = [point]
        self.pub.publish(msg)

    def call(self, client, request, timeout=5.0):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return future.result()


def start(command, log):
    return subprocess.Popen(command, stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(process):
    if process and process.poll() is None:
        try:
            os.killpg(process.pid, 2)
            process.wait(timeout=5)
        except Exception:                               # noqa: BLE001
            os.killpg(process.pid, 9)


def read(log):
    return open(log).read()


def wait_for(text, log, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if text in read(log):
            return True
        time.sleep(0.2)
    return False


def goals(log):
    return [line for line in read(log).splitlines() if 'GOAL ' in line]


def main():
    work = tempfile.mkdtemp(prefix='bridge_check_')
    urdf = os.path.join(work, 'robot.urdf')
    model = subprocess.check_output(['ros2', 'pkg', 'prefix', 'dobot_description']).decode().strip()
    from dobot_real_control.safe_urdf import build_description
    config = os.path.join(HERE, '..', 'config', 'safety.yaml')
    xml = build_description(os.path.join(model, 'share/dobot_description/model/magician_standalone.urdf.xacro'), 'gripper', config)
    open(urdf, 'w').write(xml)
    procs = {}
    log = lambda n: os.path.join(work, n + '.log')          # noqa: E731
    procs['rsp'] = start(['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args',
                          '-p', f'robot_description:={xml}'], log('rsp'))
    fake_args = ['python3', os.path.join(HERE, 'fake_dobot.py'), '--ros-args', '-p']
    procs['fake'] = start(fake_args + ['initial:=[0.0, 30.0, 50.0, 0.0]'], log('fake'))
    procs['bridge'] = start(['ros2', 'run', 'dobot_real_control', 'arm_bridge', '--ros-args', '--params-file', config], log('bridge'))
    rclpy.init()
    try:
        check('bridge sets up its protection from /robot_description', wait_for('protection ready', log('bridge')),
              read(log('bridge')).strip().splitlines()[-1][-160:])

        # --- what rqt does to find and load the controller ---------------------------------------------------------
        from rqt_joint_trajectory_controller.joint_limits_urdf import get_joint_limits, subscribe_to_robot_description
        from rqt_joint_trajectory_controller.utils import (ControllerLister, ControllerManagerLister, filter_by_state,
                                                           filter_by_type)
        lister = ControllerManagerLister()                # rqt asks again every second: DDS discovery may take a moment
        managers = []
        for _ in range(20):
            managers = lister()
            if managers:
                break
            time.sleep(0.5)
        check('rqt finds the controller manager', '/controller_manager' in managers, str(managers))
        controllers = ControllerLister('/controller_manager')()
        active = filter_by_state(filter_by_type(controllers, 'JointTrajectoryController', match_substring=True), 'active')
        check('rqt finds an active JointTrajectoryController', len(active) == 1 and active[0].name == 'arm_controller')
        names = ['/'.join(i.split('/')[:-1]) for i in active[0].claimed_interfaces]
        check('its joints are the four arm joints and the gripper', names == JOINTS + ['magician_joint_prismatic_l'], str(names))
        probe = rclpy.create_node('limits_probe')
        subscribe_to_robot_description(probe)
        end = time.monotonic() + 5
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.1)
            try:
                limits = get_joint_limits(probe, names)
                if limits:
                    break
            except Exception:                           # noqa: BLE001
                pass
        probe.destroy_node()
        check('rqt gets the slider limits from the URDF', all(j in limits for j in names),
              ', '.join(f'{j[-1]}:{math.degrees(limits[j]["min_position"]):.0f}..{math.degrees(limits[j]["max_position"]):.0f}'
                        for j in JOINTS if j in limits))
        check('SAFETY MODE: the sliders of rqt only go to the safe ranges (base +-88 deg, rear arm 2..83 deg)',
              abs(math.degrees(limits['magician_joint_1']['max_position']) - 88.0) < 0.01
              and abs(math.degrees(limits['magician_joint_1']['min_position']) + 88.0) < 0.01
              and abs(math.degrees(limits['magician_joint_2']['min_position']) - 2.0) < 0.01)
        check('the gripper slider goes from 0 to 13.5 mm',
              limits['magician_joint_prismatic_l']['min_position'] == 0.0
              and abs(limits['magician_joint_prismatic_l']['max_position'] - 0.0135) < 1e-6)

        op = Operator()
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(op)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        end = time.monotonic() + 10
        while op.state is None and time.monotonic() < end:
            time.sleep(0.1)
        check('controller_state shows the robot pose (J3 relative) and the jaws',
              op.state is not None and len(op.state) == 5 and all(abs(a - b) < 1e-3 for a, b in zip(op.state, [0, rad(30), rad(20), 0, 0])),
              str(None if op.state is None else [round(math.degrees(v), 2) for v in op.state]))

        # --- motion off: nothing is sent -----------------------------------------------------------------------------
        # left-over slider values, as rqt keeps them: J1 and J3 far from the robot (0 and 20 deg), the gripper "open" while closed
        op.command = [rad(10), rad(30), rad(45), 0.0]
        op.grip = 0.0135
        time.sleep(2.0)
        check('motion OFF: the slider command sends no goal', not goals(log('fake')))

        # --- enable: left-over sliders are ignored, moved ones are followed -------------------------------------------
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        check('enable accepted at a safe pose', reply is not None and reply.success, getattr(reply, 'message', None))
        time.sleep(3.0)
        check('left-over sliders (J1, J3, gripper) are ignored: nothing is sent, the log says which',
              not goals(log('fake')) and 'J1, J3, gripper are away from the robot pose' in read(log('bridge')))
        check('the sliders in sync with the robot (J2, J4) are followed', 'slider J2 is followed now' in read(log('bridge'))
              and 'slider J4 is followed now' in read(log('bridge')) and 'slider J1 is followed' not in read(log('bridge')))
        check('~/status says what is followed', op.status is not None and 'motion=ON' in op.status and 'following=J2,J4' in op.status,
              str(op.status))
        op.command = [rad(30), rad(30), rad(45), 0.0]   # the operator moves the J1 slider (J3 stays at its left-over value)
        time.sleep(4.0)
        sent = goals(log('fake'))
        check('J1 slider moved -> exactly one MOVJ_ANGLE goal; J3 (left over, not touched) is not applied',
              len(sent) == 1 and '30.00 30.00 50.00 0.00' in sent[0] and 'motion_type=4' in sent[0], '; '.join(sent))
        check('the left-over gripper slider still does nothing', 'GRIPPER' not in read(log('fake')))
        check('speed ratio never above 0.3', all(float(g.split('ratio=')[1].split()[0]) <= 0.3 for g in sent))
        check('the robot (state) follows to J1 = 30 deg', abs(op.state[0] - rad(30)) < rad(0.5),
              f'{math.degrees(op.state[0]):.2f}')
        before = len(goals(log('fake')))
        time.sleep(1.5)
        check('no further goals while the sliders rest', len(goals(log('fake'))) == before)

        # --- table: ask for a pose far below the table --------------------------------------------------------------
        op.command = [rad(30), rad(75), rad(-5), 0.0]       # J2 = 75, theta3 = 70
        time.sleep(6.0)
        from dobot_real_control import safety as sf
        from dobot_visualization_tools_v2.kinematics import ArmParams
        s = sf.Safety(ArmParams(dz=-104.84), table_z=-131.305, clearance=15.0)
        z = sf.tip_z(s, op.state)
        check('table: the gripper tip stays above table + clearance', z >= FLOOR_Z - 1.0, f'tip z = {z:.1f} mm, floor {FLOOR_Z:.1f}')
        check('table: the bridge reported it', 'closer than' in read(log('bridge')))

        # --- back up, then a target outside the range is clamped ----------------------------------------------------
        op.command = [rad(30), rad(30), rad(20), 0.0]
        time.sleep(5.0)
        check('moving back up is allowed', abs(op.state[1] - rad(30)) < rad(0.6), f'J2 = {math.degrees(op.state[1]):.2f}')
        op.command = [rad(200), rad(30), rad(20), 0.0]
        time.sleep(8.0)
        last = goals(log('fake'))[-1]
        target1 = float(last.split('GOAL ')[1].split()[0])
        check('SAFETY MODE: J1 = 200 deg is limited to 88 deg, far from the stop', abs(target1 - 88.0) < 0.01, last)
        check('SAFETY MODE: the bridge says so', 'SAFETY MODE: J1 limited' in read(log('bridge')))

        # --- gripper slider ---------------------------------------------------------------------------------------------
        op.command = [rad(0), rad(30), rad(20), 0.0]                  # back to the middle first (J1 is at 88 deg)
        time.sleep(7.0)
        gripper_calls = lambda: [x for x in read(log('fake')).splitlines() if 'GRIPPER' in x]       # noqa: E731
        op.grip = 0.007                                              # dead zone: nothing
        time.sleep(1.5)
        check('gripper: slider in the dead zone does nothing', not gripper_calls())
        op.grip = 0.0135
        time.sleep(2.5)
        check('gripper: slider to 13.5 mm -> one "open" service call', len(gripper_calls()) == 1 and 'open' in gripper_calls()[0],
              '; '.join(gripper_calls()))
        check('gripper: the controller state shows the jaws open', abs(op.state[4] - 0.0135) < 1e-6)
        time.sleep(1.5)
        check('gripper: no repeated calls while the slider rests', len(gripper_calls()) == 1)
        op.grip = 0.0
        time.sleep(2.5)
        check('gripper: slider to 0 -> one "close" service call', len(gripper_calls()) == 2 and 'close' in gripper_calls()[1])

        # --- stop during a long move ---------------------------------------------------------------------------------
        op.command = [rad(-100), rad(30), rad(20), 0.0]
        time.sleep(1.5)
        reply = op.call(op.stop_client, Trigger.Request())
        time.sleep(1.0)
        pose_after = list(op.state)
        check('stop: the running goal is cancelled', 'CANCELED' in read(log('fake')), getattr(reply, 'message', None))
        time.sleep(2.0)
        check('stop: the arm stays where it was and no new goal follows',
              all(abs(a - b) < 1e-3 for a, b in zip(pose_after, op.state)) and read(log('fake')).count('GOAL ') == len(goals(log('fake'))))
        n = len(goals(log('fake')))
        op.command = [rad(0), rad(30), rad(20), 0.0]
        time.sleep(2.0)
        check('stop: motion stays OFF afterwards', len(goals(log('fake'))) == n)
        op.grip = 0.0135
        time.sleep(2.0)
        check('stop: the gripper slider does nothing while the motion is off', len(gripper_calls()) == 2)
        op.grip = None
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        time.sleep(2.5)
        check('stop: switching on again with the old slider values (far from the robot) sends nothing',
              reply is not None and reply.success and len(goals(log('fake'))) == n)
        reply = op.call(op.enable_client, SetBool.Request(data=False))

        # --- refusals -----------------------------------------------------------------------------------------------
        stop(procs['fake'])
        procs['fake'] = start(fake_args + ['initial:=[0.0, -4.76, 94.34, 0.0]', '-p', 'alarms:=[44, 49]'], log('fake2'))
        time.sleep(3.0)
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        check('enable refused while the robot reports alarms', reply is not None and not reply.success and 'alarm' in reply.message,
              getattr(reply, 'message', None))
        procs['fake'].terminate()
        stop(procs['fake'])
        procs['fake'] = start(fake_args + ['initial:=[0.0, -4.76, 94.34, 0.0]'], log('fake3'))
        time.sleep(3.0)
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        check('enable refused in the folded rest pose (outside the ranges): home first',
              reply is not None and not reply.success and 'homing' in reply.message, getattr(reply, 'message', None))
        # the base was dragged by hand beyond the safe range (100 deg) but inside what the validator accepts
        stop(procs['fake'])
        procs['fake'] = start(fake_args + ['initial:=[100.0, 30.0, 50.0, 0.0]'], log('fake5'))
        time.sleep(3.0)
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        check('SAFETY MODE: base at 100 deg (beyond the safe range): switching on is allowed so that it can come back',
              reply is not None and reply.success, getattr(reply, 'message', None))
        op.command = list(op.state[:4])
        time.sleep(1.5)
        op.command = [rad(115), rad(30), rad(20), 0.0]
        time.sleep(3.0)
        check('SAFETY MODE: it cannot go further out (115 deg asked, no goal)', not goals(log('fake5')))
        op.command = [rad(40), rad(30), rad(20), 0.0]
        time.sleep(5.0)
        check('SAFETY MODE: it can come back (goal to 40 deg)', goals(log('fake5')) and 'GOAL 40.00' in goals(log('fake5'))[0],
              '; '.join(goals(log('fake5'))))
        reply = op.call(op.enable_client, SetBool.Request(data=False))
        stop(procs['fake'])
        procs['fake'] = start(fake_args + ['initial:=[0.0, 30.0, 50.0, 0.0]', '-p', 'reject:=true'], log('fake4'))
        time.sleep(3.0)
        reply = op.call(op.enable_client, SetBool.Request(data=True))
        check('enable accepted again at a safe pose', reply is not None and reply.success, getattr(reply, 'message', None))
        op.command = list(op.state)
        time.sleep(1.0)
        op.command = [rad(10), rad(30), rad(20), 0.0]
        time.sleep(3.0)
        check('a goal rejected by the PTP server switches the motion OFF', 'REJECTED' in read(log('bridge')))
    finally:
        for p in procs.values():
            stop(p)
        if 'executor' in locals():
            executor.shutdown()
            spinner.join(timeout=3)
        rclpy.try_shutdown()
    print(f'\n{sum(results)}/{len(results)} checks passed   (logs in {work})')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
