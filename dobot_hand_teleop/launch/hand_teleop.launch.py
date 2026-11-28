"""Teleoperation of the Dobot Magician with the pose of your hand (MediaPipe), in Gazebo world 2.

    ros2 launch dobot_hand_teleop hand_teleop.launch.py

Starts
  * the simulation: Gazebo world 2 with a 20 mm cube, the robot with grasping finger pads, the controllers;
  * the display of visualization_v3: monitor window (gripper-tip TCP, formulas, side/top views, reachable region) and RViz;
  * the teleoperation controller (hand pose -> joint trajectory);
  * the hand tracker: webcam + MediaPipe, with a preview window (run with the Python of the MediaPipe environment).

Move your palm inside the control box shown in the preview: left/right, up/down, towards/away from the camera = the
gripper tip moves; roll your hand = the gripper turns; pinch thumb and index finger = the gripper closes.
Keys in the preview: c = put the box on your hand, space = pause, q = quit.

Arguments (defaults in brackets):
    camera:=1           [0]     /dev/video<N>
    python:=...         [~/python_env/dobot_handpose/bin/python]  Python with mediapipe and opencv
    preview:=false      [true]  no preview window
    headless:=true      [false] Gazebo without its window
    rviz:=false         [true]  no RViz
    region:=false       [true]  no reachable region in RViz
    use_sim_time:=true  [false] RViz follows /clock
    ground_margin:=...  [4.0]   mm the gripper tip stays above the table (also cuts the reachable region)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('dobot_hand_teleop')
    visualization_share = get_package_share_directory('dobot_visualization_tools_v2')
    config = os.path.join(share, 'config', 'teleop.yaml')
    venv_python = os.path.expanduser('~/python_env/dobot_handpose/bin/python')
    default_python = venv_python if os.path.exists(venv_python) else 'python3'

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim_world2.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless')}.items())

    display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(visualization_share, 'launch', 'visualization_v3.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz'), 'region': LaunchConfiguration('region'),
                          'use_sim_time': LaunchConfiguration('use_sim_time'),
                          'ground_margin': LaunchConfiguration('ground_margin')}.items())

    controller = Node(
        package='dobot_hand_teleop', executable='teleop_controller', name='teleop_controller', output='screen',
        parameters=[config, {'height_min': ParameterValue(
            PythonExpression([LaunchConfiguration('ground_margin'), ' / 1000.0']), value_type=float)}])

    tracker = ExecuteProcess(
        cmd=[LaunchConfiguration('python'), '-m', 'dobot_hand_teleop.hand_tracker', '--ros-args',
             '--params-file', config,
             '-p', ['camera:=', LaunchConfiguration('camera')],
             '-p', ['preview:=', LaunchConfiguration('preview')]],
        name='hand_tracker', output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='0', description='/dev/video<N>'),
        DeclareLaunchArgument('python', default_value=default_python,
                              description='Python with mediapipe and opencv (the hand tracker runs with it)'),
        DeclareLaunchArgument('preview', default_value='true', description='show the preview window'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='true', description='open RViz'),
        DeclareLaunchArgument('region', default_value='true', description='reachable region in RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='RViz follows /clock'),
        DeclareLaunchArgument('ground_margin', default_value='4.0', description='tip clearance above the table [mm]'),
        simulation,
        display,
        controller,
        tracker,
    ])
