"""The robot description for the real robot with the safety ranges as joint limits.

rqt_joint_trajectory_controller, RViz and the monitor of visualization_v3 read the joint limits (slider ranges, "position
within limits" bars, the green reachable region) from /robot_description. Publishing the URDF with the SAFE ranges there
makes every window show what the safety mode allows, instead of the wider ranges of the stack.
"""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

from . import safety as sf

JOINTS = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4')


def load_parameters(path):
    """The ros__parameters of arm_bridge in a YAML file ({} when the file has none)."""
    import yaml
    with open(path) as handle:
        data = yaml.safe_load(handle) or {}
    return data.get('arm_bridge', {}).get('ros__parameters', {})


def safety_from_parameters(values):
    """A Safety (no tool, no table) with the ranges of the parameters; defaults for what is missing."""
    from dobot_visualization_tools_v2.kinematics import ArmParams
    flat = lambda pairs: [v for pair in pairs for v in pair]                    # noqa: E731
    return sf.Safety(
        ArmParams(), table_z=0.0,
        limits_deg=sf.pairs(values.get('validator_limits_deg', flat(sf.HARD_LIMITS_DEG))),
        theta3_abs_deg=tuple(float(v) for v in values.get('validator_theta3_deg', sf.HARD_THETA3_DEG)),
        safe_limits_deg=sf.pairs(values.get('safe_limits_deg', flat(sf.SAFE_LIMITS_DEG))),
        safe_theta3_deg=tuple(float(v) for v in values.get('safe_theta3_deg', sf.SAFE_THETA3_DEG)),
        margin_deg=float(values.get('safety_margin_deg', 2.0)))


def restrict_limits(urdf_xml, safety):
    """urdf_xml with the limits of joints 1..4 replaced by the safe ranges (degrees -> radians)."""
    bounds = sf.safe_bounds_deg(safety)
    root = ET.fromstring(urdf_xml)
    found = 0
    for joint in root.iter('joint'):
        if joint.get('name') in JOINTS:
            lo, hi = bounds[JOINTS.index(joint.get('name'))]
            limit = joint.find('limit')
            limit.set('lower', f'{math.radians(lo):.6f}')
            limit.set('upper', f'{math.radians(hi):.6f}')
            found += 1
    if found != len(JOINTS):
        raise ValueError(f'found {found} of the 4 arm joints in the URDF')
    return ET.tostring(root, encoding='unicode')


def build_description(model_path, tool, config_path):
    """xacro of the real robot (4 DOF, given tool), with the safe joint limits."""
    xml = subprocess.check_output(['xacro', model_path, 'DOF:=4', 'use_camera:=false', f'tool:={tool}']).decode()
    return restrict_limits(xml, safety_from_parameters(load_parameters(config_path)))


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('dobot_real_control'), 'config', 'safety.yaml')
