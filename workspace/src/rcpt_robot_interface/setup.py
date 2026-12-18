import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_robot_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_robot_interface']),
        ('share/rcpt_robot_interface', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Robot platform adapters (mock, Nav2 escort; Unitree G1 bridge later)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'localization_metrics_node = rcpt_robot_interface.localization_metrics:main',
            'localization_prior_node = rcpt_robot_interface.localization_prior:main',
            'localization_ready_node = rcpt_robot_interface.localization_ready:main',
            'localization_supervisor_node = rcpt_robot_interface.localization_supervisor:main',
            'mock_robot_node = rcpt_robot_interface.mock_robot:main',
            'nav2_escort_node = rcpt_robot_interface.nav2_escort:main',
            'alpamayo_escort_node = rcpt_robot_interface.alpamayo_escort:main',
            'people_tracker_node = rcpt_robot_interface.people_tracker_node:main',
            'lio_odom_node = rcpt_robot_interface.lio_odom:main',
            'leg_odom_node = rcpt_robot_interface.leg_odom:main',
            'g1_bridge_node = rcpt_robot_interface.g1_bridge:main',
            'utlidar_relay_node = rcpt_robot_interface.utlidar_relay:main',
            'initial_pose_node = rcpt_robot_interface.initial_pose:main',
            'localization_watch_node = rcpt_robot_interface.localization_watch:main',
            'depth_cloud_node = rcpt_robot_interface.depth_cloud:main',
            'costmap_view_node = rcpt_robot_interface.costmap_view:main',
        ],
    },
)
