import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_telemetry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_telemetry']),
        ('share/rcpt_telemetry', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='End-to-end / per-component latency and resource logging',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'telemetry_node = rcpt_telemetry.node:main',
            'resource_monitor = rcpt_telemetry.node:monitor_main',
        ],
    },
)
