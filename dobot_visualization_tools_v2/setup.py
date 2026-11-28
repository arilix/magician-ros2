from glob import glob

from setuptools import setup

package_name = 'dobot_visualization_tools_v2'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mobi',
    maintainer_email='mobi@example.com',
    description='Forward-kinematics monitor (live joints, TCP, matrix, formulas, URDF side/top views) '
                'and a green reachable-region marker for RViz',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dobot_fk_monitor = dobot_visualization_tools_v2.monitor:main',
            'dobot_reachable_region = dobot_visualization_tools_v2.reachable_region:main',
        ],
    },
)
