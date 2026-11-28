import math
import os
import shutil

import pytest
from dobot_visualization_tools_v2.urdf_robot import UrdfRobot

from dobot_real_control import safe_urdf
from dobot_real_control import safety as sf

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'safety.yaml')
MINIMAL = """<robot name="r">
  <link name="a"/><link name="b"/>
  <joint name="magician_joint_1" type="revolute"><parent link="a"/><child link="b"/><limit lower="-2.2" upper="2.2" effort="1" velocity="1"/></joint>
  <joint name="magician_joint_2" type="revolute"><parent link="a"/><child link="b"/><limit lower="-0.1" upper="1.5" effort="1" velocity="1"/></joint>
  <joint name="magician_joint_3" type="revolute"><parent link="a"/><child link="b"/><limit lower="-0.3" upper="1.2" effort="1" velocity="1"/></joint>
  <joint name="magician_joint_4" type="revolute"><parent link="a"/><child link="b"/><limit lower="-2.6" upper="2.6" effort="1" velocity="1"/></joint>
</robot>"""


def test_yaml_of_the_package_gives_the_documented_defaults():
    values = safe_urdf.load_parameters(CONFIG)
    safety = safe_urdf.safety_from_parameters(values)
    assert sf.safe_bounds_deg(safety) == ((-88.0, 88.0), (2.0, 83.0), (-13.0, 68.0), (-88.0, 88.0))
    assert safety.limits_deg == sf.HARD_LIMITS_DEG


def test_missing_parameters_fall_back_to_the_safe_defaults():
    assert sf.safe_bounds_deg(safe_urdf.safety_from_parameters({}))[0] == (-88.0, 88.0)


def test_restrict_limits_rewrites_only_the_four_arm_joints():
    safety = safe_urdf.safety_from_parameters({})
    limits = UrdfRobot(safe_urdf.restrict_limits(MINIMAL, safety)).limits()
    for name, (lo, hi) in zip(safe_urdf.JOINTS, sf.safe_bounds_deg(safety)):
        assert math.degrees(limits[name][0]) == pytest.approx(lo, abs=1e-3)
        assert math.degrees(limits[name][1]) == pytest.approx(hi, abs=1e-3)


def test_restrict_limits_needs_all_four_joints():
    with pytest.raises(ValueError):
        safe_urdf.restrict_limits(MINIMAL.replace('magician_joint_4', 'other'), safe_urdf.safety_from_parameters({}))


@pytest.mark.skipif(shutil.which('xacro') is None, reason='xacro not available')
def test_real_description_has_the_safe_ranges_and_keeps_the_gripper():
    from ament_index_python.packages import get_package_share_directory
    model = os.path.join(get_package_share_directory('dobot_description'), 'model', 'magician_standalone.urdf.xacro')
    xml = safe_urdf.build_description(model, 'gripper', CONFIG)
    robot = UrdfRobot(xml)
    assert math.degrees(robot.limits()['magician_joint_1'][1]) == pytest.approx(88.0, abs=1e-3)
    assert robot.has_link('magician_link_gripper_core') and 'magician_joint_prismatic_l' in robot.limits()
