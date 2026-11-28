"""Dobot Magician in Gazebo world 2 (a 20 mm cube on the ground), with gripper fingers that can grasp it.

    ros2 launch dobot_hand_teleop sim_world2.launch.py

Starts Gazebo (world dobot_world2), robot_state_publisher, the robot (xacro option finger_collision:=true:
finger-pad collision shapes with high friction) and the ros2_control controllers of dobot_gazebo (the controller manager
runs at 1000 Hz so that the joints follow commands about six times faster). No RViz and no rqt: the
visualization (visualization_v3) and the teleoperation are started by hand_teleop.launch.py.

    headless:=true     Gazebo server only, no Gazebo window (for tests)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_NAME = 'dobot_world2'
ROBOT_NAME = 'magician'


def _with_existing(var, *new_paths):
    return os.pathsep.join([*new_paths, os.environ.get(var, '')]).rstrip(os.pathsep)


def generate_launch_description():
    gazebo_share = get_package_share_directory('dobot_gazebo')
    description_share = get_package_share_directory('dobot_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    world = os.path.join(get_package_share_directory('dobot_hand_teleop'), 'worlds', 'dobot_world2.sdf')
    model = os.path.join(gazebo_share, 'urdf', 'magician_gazebo.urdf.xacro')

    # Gazebo resolves package://dobot_description/... relative to this directory.
    resource_path = os.path.dirname(description_share)

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model, ' finger_collision:=true']), value_type=str)
    # What Gazebo simulates gets 1 mm of extra travel on the gripper jaws (a jaw on its joint limit can stick);
    # /robot_description keeps the real limits.
    simulated_robot = Command([FindExecutable(name='xacro'), ' ', model, ' finger_collision:=true jaw_physics_margin:=0.001'])

    gazebo_args = {'on_exit_shutdown': 'true'}
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={**gazebo_args, 'gz_args': f'-r {world}'}.items(),
        condition=UnlessCondition(LaunchConfiguration('headless')))
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={**gazebo_args, 'gz_args': f'-s -r {world}'}.items(),
        condition=IfCondition(LaunchConfiguration('headless')))

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-string', simulated_robot, '-name', ROBOT_NAME, '-world', WORLD_NAME])

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])

    def spawner(controller):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[controller, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60'])

    joint_state_broadcaster = spawner('joint_state_broadcaster')
    arm_controller = spawner('arm_controller')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server only, no window'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', _with_existing('IGN_GAZEBO_RESOURCE_PATH', resource_path)),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', _with_existing('GZ_SIM_RESOURCE_PATH', resource_path)),
        gazebo,
        gazebo_headless,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        # Controllers can only be loaded once the robot (and with it the Gazebo ros2_control plugin) exists.
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[joint_state_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_state_broadcaster, on_exit=[arm_controller])),
    ])
