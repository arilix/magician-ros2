"""Forward-kinematics monitor + green reachable region in RViz. Separate from any simulation / driver launch:
start the simulation (ros2 launch dobot_gazebo sim.launch.py) or the real robot first, then in another terminal

    ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py

Arguments (defaults in brackets):
    rviz:=false          do not open a new RViz (add a Marker display on /dobot_reachable_region yourself)
    region:=false        do not publish the reachable region
    use_sim_time:=true   for the Gazebo simulation, so that RViz follows /clock like the rest of the simulation
    joint_topic:=...     [joint_states]  use dobot_joint_states for the Dobot-API convention (with the J3 mode switch)
    tcp_topic:=...       [dobot_TCP]     TCP reported by the real driver, used for the cross-check
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('dobot_visualization_tools_v2'), 'rviz', 'dobot_v2.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='open an RViz with the robot and the region'),
        DeclareLaunchArgument('region', default_value='true', description='publish the reachable region'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='use /clock (simulation)'),
        DeclareLaunchArgument('joint_topic', default_value='joint_states'),
        DeclareLaunchArgument('tcp_topic', default_value='dobot_TCP'),
        Node(
            package='dobot_visualization_tools_v2',
            executable='dobot_fk_monitor',
            name='dobot_fk_monitor',
            output='screen',
            parameters=[{'joint_topic': LaunchConfiguration('joint_topic'),
                         'tcp_topic': LaunchConfiguration('tcp_topic')}],
        ),
        Node(
            package='dobot_visualization_tools_v2',
            executable='dobot_reachable_region',
            name='dobot_reachable_region',
            output='screen',
            condition=IfCondition(LaunchConfiguration('region')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_dobot_v2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
