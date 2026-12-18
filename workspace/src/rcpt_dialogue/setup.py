import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_dialogue'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_dialogue']),
        ('share/rcpt_dialogue', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Orchestrator / state machine tying the pipeline together',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dialogue_node = rcpt_dialogue.node:main'
        ],
    },
)
