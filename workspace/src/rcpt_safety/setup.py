import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_safety']),
        ('share/rcpt_safety', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Validates intents against the map and policy before anything acts on them',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_node = rcpt_safety.node:main'
        ],
    },
)
