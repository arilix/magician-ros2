"""Mapping from the hand to joint commands: directions, limits, smoothing, gripper."""
import math

import numpy as np
import pytest
from dobot_visualization_tools_v2.kinematics import ArmParams, forward

from dobot_hand_teleop.ik import JointLimits, Region
from dobot_hand_teleop.teleop_logic import GRIPPER_CLOSED, GRIPPER_OPEN, HandTeleop, TeleopConfig

TIP = ArmParams(dz=-104.8)
LIMITS = JointLimits()
TABLE = -0.1313


@pytest.fixture()
def teleop():
    cfg = TeleopConfig()
    region = Region(TIP, LIMITS, z_min=(TABLE + cfg.height_min) * 1000.0)
    t = HandTeleop(TIP, LIMITS, region, TABLE, cfg)
    t.reset(0.0, 0.7, 0.2, 0.0, GRIPPER_OPEN)
    return t


def settle(t, seconds=3.0, dt=0.03):
    cmd = None
    for _ in range(int(seconds / dt)):
        cmd = t.step(dt)
    return cmd


def test_reset_starts_at_the_present_pose(teleop):
    pose = forward(TIP, 0.1, 0.7, 0.9, 0.2)
    teleop.reset(0.1, 0.7, 0.2, 0.2, 0.01)
    assert teleop.tip == pytest.approx((pose.x / 1000, pose.y / 1000, pose.z / 1000))
    assert teleop.gripper == pytest.approx(0.01)
    teleop.reset(0.1, 0.7, 0.2, 0.2, 0.0)                 # a jaw reported at its limit is brought inside the margin
    assert teleop.gripper == GRIPPER_CLOSED
    first = teleop.step(0.03)                       # no hand yet: it stays where it is
    assert first.joints[:4] == pytest.approx((0.1, 0.7, 0.2, 0.2), abs=1e-3)


def test_directions(teleop):
    teleop.set_hand(0.0, 0.0, 0.0, 0.0, 1.0)
    base = settle(teleop).tip
    teleop.set_hand(0.8, 0.0, 0.0, 0.0, 1.0)
    right = settle(teleop).tip
    assert right[1] < base[1] - 0.05                 # the operator's right is -y
    teleop.set_hand(0.0, 0.8, 0.0, 0.0, 1.0)
    up = settle(teleop).tip
    assert up[2] > base[2] + 0.03
    teleop.set_hand(0.0, 0.0, 0.8, 0.0, 1.0)
    near = settle(teleop).tip
    assert near[0] > base[0] + 0.03                  # towards the camera = forward = +x
    teleop.set_hand(0.0, 0.0, -0.8, 0.0, 1.0)
    far = settle(teleop).tip
    assert far[0] < base[0] - 0.03


def test_the_tip_never_goes_below_the_table_clearance(teleop):
    teleop.set_hand(0.0, -1.0, 0.0, 0.0, 1.0)
    cmd = settle(teleop)
    assert cmd.tip[2] >= TABLE + teleop.cfg.height_min - 1e-4
    assert cmd.tip[2] == pytest.approx(TABLE + teleop.cfg.height_min, abs=1e-3)   # and it does get close to it
    assert cmd.reachable


def test_random_hands_always_give_reachable_commands_inside_the_limits(teleop):
    rng = np.random.default_rng(5)
    for _ in range(400):
        teleop.set_hand(*rng.uniform(-1.2, 1.2, 3), rng.uniform(-2, 2), rng.uniform(0, 1.5))
        for _ in range(5):
            cmd = teleop.step(0.03)
            assert cmd.reachable
            j1, j2, j3, j4, g = cmd.joints
            assert LIMITS.j1[0] - 1e-9 <= j1 <= LIMITS.j1[1] + 1e-9
            assert LIMITS.j2[0] - 1e-9 <= j2 <= LIMITS.j2[1] + 1e-9
            assert LIMITS.j3[0] - 1e-9 <= j3 <= LIMITS.j3[1] + 1e-9
            assert LIMITS.j4[0] - 1e-9 <= j4 <= LIMITS.j4[1] + 1e-9
            assert GRIPPER_CLOSED - 1e-12 <= g <= GRIPPER_OPEN + 1e-12      # always 0.5 mm away from the joint limits
            assert cmd.tip[2] >= TABLE + teleop.cfg.height_min - 2e-4


def test_speed_limit_and_no_jump(teleop):
    teleop.set_hand(1.0, 1.0, 1.0, 0.0, 1.0)
    previous = teleop.tip
    for _ in range(40):
        cmd = teleop.step(0.03)
        assert math.dist(cmd.tip, previous) <= teleop.cfg.max_speed * 0.03 + 1e-9
        previous = cmd.tip


def test_gripper_mapping_and_rate(teleop):
    cfg = teleop.cfg
    assert teleop.pinch_to_gripper(cfg.pinch_closed) == GRIPPER_CLOSED and teleop.pinch_to_gripper(0.0) == GRIPPER_CLOSED
    assert teleop.pinch_to_gripper(cfg.pinch_open) == pytest.approx(GRIPPER_OPEN)
    assert teleop.pinch_to_gripper(5.0) == pytest.approx(GRIPPER_OPEN)
    mid = 0.5 * (cfg.pinch_closed + cfg.pinch_open)
    assert teleop.pinch_to_gripper(mid) == pytest.approx((GRIPPER_OPEN + GRIPPER_CLOSED) / 2)
    teleop.set_hand(0.0, 0.0, 0.0, 0.0, 0.0)          # pinch closed
    previous = teleop.gripper
    for _ in range(20):
        cmd = teleop.step(0.01)
        assert previous - cmd.joints[4] <= cfg.gripper_speed * 0.01 + 1e-12
        previous = cmd.joints[4]
    assert settle(teleop).joints[4] == pytest.approx(GRIPPER_CLOSED, abs=1e-9)
    teleop.set_hand(0.0, 0.0, 0.0, 0.0, 1.0)
    assert settle(teleop).joints[4] == pytest.approx(GRIPPER_OPEN, abs=1e-9)


def test_tool_yaw_follows_hand_roll_and_j4_compensates_the_base(teleop):
    teleop.set_hand(0.7, 0.0, 0.0, math.radians(30), 1.0)         # clockwise hand, and a base turned a little
    cmd = settle(teleop)
    assert cmd.yaw == pytest.approx(-math.radians(30), abs=1e-3)   # clockwise tool = negative yaw
    j1, j4 = cmd.joints[0], cmd.joints[3]
    assert j1 + j4 == pytest.approx(cmd.yaw, abs=1e-6)             # r = J1 + J4
    teleop.set_hand(0.0, 0.0, 0.0, math.radians(170), 1.0)
    assert abs(settle(teleop).yaw) <= teleop.cfg.yaw_limit + 1e-9  # limited


def test_commanded_tip_matches_forward_kinematics_of_the_joints(teleop):
    teleop.set_hand(0.3, 0.2, -0.4, 0.2, 0.6)
    cmd = settle(teleop)
    j1, j2, j3, j4, _ = cmd.joints
    pose = forward(TIP, j1, j2, j2 + j3, j4)
    assert (pose.x / 1000, pose.y / 1000, pose.z / 1000) == pytest.approx(cmd.tip, abs=2e-4)
