"""Forward-kinematics matrix window. Separate from sim.launch.py: start the simulation first
(ros2 launch dobot_gazebo sim.launch.py), then in another terminal:

    ros2 launch dobot_gazebo fk_matrix.launch.py

It only needs /robot_description and /joint_states, so it also works with the real robot.
The default matrix is magician_base_link -> magician_link_gripper_core; change it with e.g.
    ros2 launch dobot_gazebo fk_matrix.launch.py end_effector_frame:=magician_link_3
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'base_frame', default_value='magician_base_link',
            description='Frame the matrix is expressed in (origin on the joint-1 axis).'),
        DeclareLaunchArgument(
            'end_effector_frame', default_value='magician_link_gripper_core',
            description='Frame whose pose is shown (rotates with joint 4).'),
        Node(
            package='dobot_gazebo',
            executable='fk_matrix_gui.py',
            name='fk_matrix_gui',
            output='screen',
            parameters=[{
                'base_frame': LaunchConfiguration('base_frame'),
                'end_effector_frame': LaunchConfiguration('end_effector_frame'),
            }],
        ),
    ])
