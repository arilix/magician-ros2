"""Inverse kinematics and the reachable region, checked against the forward model and the URDF chain."""
import math
import subprocess

import numpy as np
import pytest
from dobot_visualization_tools_v2.kinematics import ArmParams, forward, planar_reach
from dobot_visualization_tools_v2.urdf_robot import UrdfRobot, load_link_meshes, tool_tip

from dobot_hand_teleop.ik import JointLimits, Region, planar_solutions, solve, solve_planar

LIMITS = JointLimits()
TIP = ArmParams(dz=-104.8)
TABLE_MM = -131.3


def random_pose(rng):
    return (math.radians(rng.uniform(-120, 120)), math.radians(rng.uniform(-4, 89)),
            math.radians(rng.uniform(-14, 69)))


def test_planar_solutions_reach_the_requested_point():
    rng = np.random.default_rng(1)
    for _ in range(200):
        j1, j2, j3 = random_pose(rng)
        rho, z = planar_reach(TIP, j2, j2 + j3)
        for s2, s3 in planar_solutions(TIP, rho, z):
            assert planar_reach(TIP, s2, s3) == pytest.approx((rho, z), abs=1e-9)


def test_solve_returns_the_joints_of_a_pose_inside_the_limits():
    rng = np.random.default_rng(2)
    for _ in range(200):
        j1, j2, j3 = random_pose(rng)
        pose = forward(TIP, j1, j2, j2 + j3, 0.0)
        sol = solve(TIP, LIMITS, pose.x, pose.y, pose.z, yaw=0.3)
        assert sol is not None
        assert (sol.j1, sol.j2, sol.j3) == pytest.approx((j1, j2, j3), abs=1e-7)
        assert sol.j1 + sol.j4 == pytest.approx(0.3)


def test_unreachable_points_have_no_solution():
    assert solve(TIP, LIMITS, 500.0, 0.0, 0.0, 0.0) is None          # too far
    assert solve(TIP, LIMITS, 20.0, 0.0, 0.0, 0.0) is None           # too close to the base
    assert solve(TIP, LIMITS, 200.0, 0.0, -300.0, 0.0) is None       # below what the arm can reach
    assert solve(TIP, LIMITS, 150.0, -80.0, -20.0, 0.0) is None      # would need J2 = -12.5 deg (limit -5)


def test_region_contains_and_projects():
    region = Region(TIP, LIMITS, z_min=TABLE_MM + 4.0)
    assert region.contains(200.0, -100.0)
    assert not region.contains(200.0, -140.0)                         # under the table
    assert not region.contains(400.0, -100.0)                         # too far
    rho, z = region.project(200.0, -140.0)
    assert z == pytest.approx(TABLE_MM + 4.0, abs=0.5) and rho == pytest.approx(200.0, abs=3.0)
    assert region.project(200.0, -100.0) == (200.0, -100.0)
    far = region.project(500.0, -100.0)
    assert region.nearest_boundary(*far) == pytest.approx(far)        # lands on the boundary
    rng = np.random.default_rng(3)
    for _ in range(300):                                              # every projected point has an IK solution
        rho, z = region.project(rng.uniform(0, 400), rng.uniform(-300, 200))
        assert solve(TIP, LIMITS, rho, 0.0, z, 0.0) is not None


@pytest.fixture(scope='module')
def robot():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('dobot_description')
        xml = subprocess.run(['xacro', f'{share}/model/magician_standalone.urdf.xacro'],
                             check=True, capture_output=True, text=True).stdout
    except Exception as exc:    # pragma: no cover
        pytest.skip(f'cannot generate the Dobot URDF: {exc}')
    return UrdfRobot(xml)


def test_ik_puts_the_urdf_gripper_tip_where_asked(robot):
    """IK -> joints -> URDF kinematic chain -> tip of the gripper = the requested point."""
    tool = robot.descendants('magician_link_gripper_core')
    tip = tool_tip(robot, load_link_meshes(robot, links=tool), 'magician_link_gripper_core')
    params = ArmParams(dz=float(tip[2]))
    for x, y, z in [(200.0, 0.0, -120.0), (230.0, 90.0, -60.0), (210.0, -70.0, -100.0), (260.0, -60.0, -125.0)]:
        sol = solve(params, LIMITS, x, y, z, yaw=0.2)
        assert sol is not None
        q = {'magician_joint_1': sol.j1, 'magician_joint_2': sol.j2, 'magician_joint_3': sol.j3,
             'magician_joint_4': sol.j4}
        flange = robot.link_poses(q, relative_to='magician_base_link')['magician_link_gripper_core']
        point = flange[:3, :3] @ np.array([0.0, 0.0, tip[2] / 1000.0]) + flange[:3, 3]
        assert point * 1000.0 == pytest.approx([x, y, z], abs=1e-6)
        assert math.atan2(flange[1, 0], flange[0, 0]) == pytest.approx(0.2, abs=1e-9)    # tool yaw
