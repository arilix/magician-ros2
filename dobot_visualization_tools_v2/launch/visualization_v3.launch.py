"""Like visualization_v2.launch.py, but for the robot with the gripper: the TCP and the reachable region are those of the
gripper tip, measured on the URDF meshes. Start the simulation (ros2 launch dobot_gazebo sim.launch.py) or the real
robot first, then in another terminal

    ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py

What differs from v2:
  * the TCP (X, Y, Z, matrix, formulas, cross-check) is the lowest point of the gripper, 104.8 mm below the flange
    for the Dobot gripper, instead of the flange;
  * the reachable region is the region of that tip, cut at the table plane (z >= table), i.e. the positions where the
    whole gripper stays above the table; it is shown in RViz and in the side / top views of the monitor.

Arguments (defaults in brackets):
    rviz:=false          do not open a new RViz (add a Marker display on /dobot_reachable_region_v3 yourself)
    region:=false        do not publish the reachable region to RViz (the monitor keeps drawing its own)
    use_sim_time:=true   for the Gazebo simulation, so that RViz follows /clock like the rest of the simulation
    ground_margin:=...   [0.0]  extra clearance above the table in mm
    joint_topic:=...     [joint_states]  use dobot_joint_states for the Dobot-API convention (with the J3 mode switch)
    tcp_topic:=...       [dobot_TCP]     TCP reported by the real driver, used by the cross-check
    control:=true        [false]  add the Control card for the REAL robot (needs dobot_real_control's arm_bridge)

It uses its own node names, topic (/dobot_reachable_region_v3) and RViz config, so it can run next to
visualization_v2.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('dobot_visualization_tools_v2'), 'rviz', 'dobot_v3.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='open an RViz with the robot and the region'),
        DeclareLaunchArgument('region', default_value='true', description='publish the reachable region to RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='use /clock (simulation)'),
        DeclareLaunchArgument('ground_margin', default_value='0.0', description='clearance above the table [mm]'),
        DeclareLaunchArgument('joint_topic', default_value='joint_states'),
        DeclareLaunchArgument('tcp_topic', default_value='dobot_TCP'),
        DeclareLaunchArgument('control', default_value='false',
                              description='add the Control card (jog / go-to / gripper / stop) for the REAL robot; '
                                          'commands go through arm_bridge'),
        Node(
            package='dobot_visualization_tools_v2',
            executable='dobot_fk_monitor',
            name='dobot_fk_monitor_v3',
            output='screen',
            parameters=[{'joint_topic': LaunchConfiguration('joint_topic'),
                         'tcp_topic': LaunchConfiguration('tcp_topic'),
                         'tcp_from_gripper': True,
                         'show_region': True,
                         'control': ParameterValue(LaunchConfiguration('control'), value_type=bool),
                         'ground_margin_mm': ParameterValue(LaunchConfiguration('ground_margin'), value_type=float)}],
        ),
        Node(
            package='dobot_visualization_tools_v2',
            executable='dobot_reachable_region',
            name='dobot_reachable_region_v3',
            output='screen',
            parameters=[{'topic': 'dobot_reachable_region_v3',
                         'tip_from_urdf': True,
                         'clip_to_ground': True,
                         'ground_margin_mm': ParameterValue(LaunchConfiguration('ground_margin'), value_type=float)}],
            condition=IfCondition(LaunchConfiguration('region')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_dobot_v3',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
