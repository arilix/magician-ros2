"""The closed-form model must reproduce the URDF kinematic chain that the real robot / simulation publish."""
import math
import subprocess

import numpy as np
import pytest

from dobot_visualization_tools_v2.kinematics import (
    ArmParams, J3_ABSOLUTE, J3_RELATIVE, forward, homogeneous, offsets_from_reference, theta3_from_joint)
from dobot_visualization_tools_v2.urdf_robot import UrdfRobot

BASE, TCP_FRAME = 'magician_base_link', 'magician_link_gripper_core'


@pytest.fixture(scope='module')
def robot():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('dobot_description')
        xml = subprocess.run(['xacro', f'{share}/model/magician_standalone.urdf.xacro'],
                             check=True, capture_output=True, text=True).stdout
    except Exception as exc:    # pragma: no cover - environment without dobot_description / xacro
        pytest.skip(f'cannot generate the Dobot URDF: {exc}')
    return UrdfRobot(xml)


def random_joints(rng):
    # inside the URDF limits: J1 +-125, J2 -5..90, J3 (relative) -15..70, J4 +-150 degrees
    return (math.radians(rng.uniform(-125, 125)), math.radians(rng.uniform(-5, 90)),
            math.radians(rng.uniform(-15, 70)), math.radians(rng.uniform(-150, 150)))


def test_matrix_matches_urdf_chain(robot):
    rng = np.random.default_rng(7)
    params = ArmParams()
    for _ in range(50):
        j1, j2, j3, j4 = random_joints(rng)
        q = {'magician_joint_1': j1, 'magician_joint_2': j2, 'magician_joint_3': j3, 'magician_joint_4': j4}
        urdf = robot.link_poses(q, relative_to=BASE)[TCP_FRAME]
        model = homogeneous(forward(params, j1, j2, theta3_from_joint(j2, j3, J3_RELATIVE), j4))
        assert np.allclose(model[:3, 3], urdf[:3, 3] * 1000.0, atol=1e-6)    # position, mm
        assert np.allclose(model[:3, :3], urdf[:3, :3], atol=1e-9)           # orientation


def test_absolute_and_relative_conventions_agree():
    j2, j3_rel = 0.7, 0.3
    assert theta3_from_joint(j2, j3_rel, J3_RELATIVE) == pytest.approx(theta3_from_joint(0.0, j2 + j3_rel, J3_ABSOLUTE))


def test_offsets_from_reference_reproduce_the_reference():
    params = ArmParams(dx=59.7, dz=-3.0)            # pretend this is what the driver reports
    j2, theta3 = 0.9, 0.6
    reference = forward(params, 0.4, j2, theta3, 0.0)
    fitted = offsets_from_reference(ArmParams(), j2, theta3, reference.rho, reference.z)
    assert fitted.dx == pytest.approx(59.7) and fitted.dz == pytest.approx(-3.0)


def test_gripper_tip_is_measured_from_the_urdf_meshes(robot):
    from dobot_visualization_tools_v2.urdf_robot import load_link_meshes, tool_tip
    tool = robot.descendants(TCP_FRAME)
    assert tool == [TCP_FRAME, 'magician_link_gripper_jaw_left', 'magician_link_gripper_jaw_right']
    tip = tool_tip(robot, load_link_meshes(robot, links=tool), TCP_FRAME)
    assert tip[2] == pytest.approx(-104.8, abs=0.2)           # the jaws end 104.8 mm below the flange
    assert abs(tip[0]) < 1.0 and abs(tip[1]) < 1.0            # ... on the flange axis
