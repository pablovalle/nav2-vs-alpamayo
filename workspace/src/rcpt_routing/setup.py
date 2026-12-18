import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_routing'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_routing']),
        ('share/rcpt_routing', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='A* directions on the floor map; PlanRoute service',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'routing_node = rcpt_routing.node:main'
        ],
    },
)
