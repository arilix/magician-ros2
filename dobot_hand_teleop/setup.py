from glob import glob

from setuptools import setup

package_name = 'dobot_hand_teleop'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mobi',
    maintainer_email='mobi@example.com',
    description='Teleoperation of the Dobot Magician with MediaPipe hand pose: position, tool yaw and a pinch gripper, '
                'in a Gazebo world with a cube the gripper can grasp',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hand_tracker = dobot_hand_teleop.hand_tracker:main',
            'teleop_controller = dobot_hand_teleop.teleop_controller:main',
        ],
    },
)
