"""Dobot Magician in Gazebo (Fortress), controlled with rqt sliders.

    ros2 launch dobot_gazebo sim.launch.py

Opens two windows: Gazebo and rqt_joint_trajectory_controller. In rqt pick the controller
manager /controller_manager and the controller arm_controller, press the red power button to
enable it, then move the sliders. There is no RViz here: the visualization launch files of
dobot_visualization_tools_v2 (visualization_v2.launch.py / visualization_v3.launch.py) open
their own RViz. Closing the Gazebo window shuts everything down.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_NAME = 'dobot_world'
ROBOT_NAME = 'magician'


def _with_existing(var, *new_paths):
    return os.pathsep.join([*new_paths, os.environ.get(var, '')]).rstrip(os.pathsep)


def generate_launch_description():
    share = get_package_share_directory('dobot_gazebo')
    description_share = get_package_share_directory('dobot_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world = os.path.join(share, 'worlds', 'dobot_world.sdf')
    model = os.path.join(share, 'urdf', 'magician_gazebo.urdf.xacro')

    # Gazebo resolves package://dobot_description/... relative to these directories.
    resource_path = os.path.dirname(description_share)

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model]), value_type=str)
    # The robot Gazebo simulates gets 1 mm of extra travel on the gripper jaws (see jaw_physics_margin in the xacro):
    # a jaw sitting exactly on its joint limit can stick. /robot_description (and so the rqt sliders) keeps the real limits.
    simulated_robot = Command([FindExecutable(name='xacro'), ' ', model, ' jaw_physics_margin:=0.001'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r {world}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-string', simulated_robot, '-name', ROBOT_NAME, '-world', WORLD_NAME],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
    )

    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[controller, '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '60'],
        )

    joint_state_broadcaster = spawner('joint_state_broadcaster')
    arm_controller = spawner('arm_controller')

    actions = [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',
                               _with_existing('IGN_GAZEBO_RESOURCE_PATH', resource_path)),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               _with_existing('GZ_SIM_RESOURCE_PATH', resource_path)),
        gazebo,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        # Controllers can only be loaded once the robot (and with it the Gazebo
        # ros2_control plugin / controller_manager) exists, so chain them.
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot, on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster, on_exit=[arm_controller])),
    ]

    try:
        get_package_share_directory('rqt_joint_trajectory_controller')
    except PackageNotFoundError:
        actions.append(LogInfo(msg=(
            '\n*** rqt_joint_trajectory_controller is not installed, so no slider window is '
            'started. Install it with:\n'
            '      sudo apt update && sudo apt install ros-humble-rqt-joint-trajectory-controller\n'
            '    Gazebo still runs; you can send commands with ros2 topic pub to '
            '/arm_controller/joint_trajectory.\n')))
    else:
        rqt = Node(
            package='rqt_joint_trajectory_controller',
            executable='rqt_joint_trajectory_controller',
            output='screen',
        )
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=arm_controller, on_exit=[rqt])))

    return LaunchDescription(actions)
