"""The REAL Dobot Magician (USB) with rqt position sliders, visualization_v3 and RViz.

    export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1          # in EVERY terminal that uses this robot
    export MAGICIAN_TOOL=gripper                            # (the launch sets it when missing)
    ros2 launch dobot_real_control real_robot_sliders.launch.py

Windows: rqt_joint_trajectory_controller (sliders), RViz and the FK monitor of visualization_v3.

Nothing moves until the motion is switched on, after homing (see README):
    ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure          # the arm moves!
    ros2 service call /arm_bridge/enable std_srvs/srv/SetBool "{data: true}"
    ros2 service call /arm_bridge/stop   std_srvs/srv/Trigger                              # stop + motion off

Arguments (defaults in brackets):
    motion:=true            [false]  start with the motion already enabled (it is still refused when not at a safe pose)
    velocity_ratio:=0.3     [0.3]    highest speed, as a fraction of the PTP server's speed (rqt's speed scaling lowers it)
    clearance:=15           [15]     mm the gripper tip must stay above the table
    safety_config:=FILE     [config/safety.yaml of this package]  safe joint ranges (SAFETY MODE: base +-88 deg ...)
    tool:=gripper           [gripper] MAGICIAN_TOOL (none, pen, suction_cup, gripper, extended_gripper)
    rviz:=false / region:=false      passed on to visualization_v3
    bringup:=false          [true]   do not start dobot_bringup (when it already runs in another terminal)
    allow_network:=true     [false]  start although ROS_LOCALHOST_ONLY is not 1 (not recommended: any computer on the
                                     network could then move the robot)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from dobot_real_control.safe_urdf import build_description, default_config


def _build(context):
    """Everything that touches the robot is created only after the network check passed."""
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' and LaunchConfiguration('allow_network').perform(context) != 'true':
        return [LogInfo(msg='\n\nREFUSING TO START: ROS_LOCALHOST_ONLY is not 1.\n'
                            'Any computer on the network (there is a foreign Gazebo simulation and other robots on this LAN)\n'
                            'could publish /arm_controller/joint_trajectory and move the real robot, or send fake /joint_states.\n'
                            'In every terminal:   export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1\n'
                            '(or add  allow_network:=true  if you really want this).\n'),
                Shutdown(reason='network not isolated')]

    description = get_package_share_directory('dobot_description')
    model = os.path.join(description, 'model', 'magician_standalone.urdf.xacro')
    tool = LaunchConfiguration('tool')
    safety_config = LaunchConfiguration('safety_config').perform(context) or default_config()
    # the URDF carries the SAFE joint ranges, so that rqt sliders, RViz and the monitor show what the safety mode allows
    robot_description = build_description(model, tool.perform(context), safety_config)

    # the bringup launch reads os.environ['MAGICIAN_TOOL'] when it is generated (SetEnvironmentVariable would only reach
    # the processes it starts), so the variable is set here, before the bringup is included
    os.environ['MAGICIAN_TOOL'] = tool.perform(context)

    return [
        SetEnvironmentVariable('MAGICIAN_TOOL', tool),
        IncludeLaunchDescription(
            # this package installs its launch file straight into share/dobot_bringup (no launch/ folder)
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('dobot_bringup'),
                                                       'dobot_magician_control_system.launch.py')),
            condition=IfCondition(LaunchConfiguration('bringup'))),

        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen', parameters=[{'robot_description': robot_description}]),

        Node(package='dobot_real_control', executable='arm_bridge', name='arm_bridge', output='screen',
             parameters=[safety_config,
                         {'motion_enabled': ParameterValue(LaunchConfiguration('motion'), value_type=bool),
                          # the monitor window owns the pneumatics; with rqt:=true the 5th rqt slider is the gripper switch
                          'gripper_slider': ParameterValue(LaunchConfiguration('rqt'), value_type=bool),
                          'velocity_ratio': ParameterValue(LaunchConfiguration('velocity_ratio'), value_type=float),
                          'clearance_mm': ParameterValue(LaunchConfiguration('clearance'), value_type=float)}]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('dobot_visualization_tools_v2'),
                                                       'launch', 'visualization_v3.launch.py')),
            launch_arguments={'rviz': LaunchConfiguration('rviz'), 'region': LaunchConfiguration('region'),
                              'ground_margin': LaunchConfiguration('clearance'), 'control': 'true'}.items()),

        # the monitor window moves the robot itself (drag its bars), so rqt is only opened on request (rqt:=true)
        Node(package='rqt_joint_trajectory_controller', executable='rqt_joint_trajectory_controller',
             name='rqt_joint_trajectory_controller', output='screen',
             condition=IfCondition(LaunchConfiguration('rqt'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motion', default_value='false', description='enable the motion at start'),
        DeclareLaunchArgument('velocity_ratio', default_value='0.3', description='highest speed (0.01 .. 1)'),
        DeclareLaunchArgument('clearance', default_value='15.0', description='mm of the gripper tip above the table'),
        DeclareLaunchArgument('tool', default_value='gripper', description='MAGICIAN_TOOL'),
        DeclareLaunchArgument('rqt', default_value='false', description='also open the rqt joint sliders'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('region', default_value='true'),
        DeclareLaunchArgument('bringup', default_value='true'),
        DeclareLaunchArgument('allow_network', default_value='false'),
        DeclareLaunchArgument('safety_config', default_value='', description='YAML with the safe joint ranges'),
        OpaqueFunction(function=_build),
    ])
