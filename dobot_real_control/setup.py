from glob import glob

from setuptools import setup

package_name = 'dobot_real_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mobi',
    maintainer_email='mobi@example.com',
    description='rqt_joint_trajectory_controller sliders for the real Dobot Magician (through the PTP action server), '
                'with table clearance and joint-range protection, shown with visualization_v3',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_bridge = dobot_real_control.arm_bridge:main',
        ],
    },
)
