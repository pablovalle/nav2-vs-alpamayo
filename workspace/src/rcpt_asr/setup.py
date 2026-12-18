import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_asr'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_asr']),
        ('share/rcpt_asr', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Speech-to-text node (plus a typed-text input for development)',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'asr_node = rcpt_asr.node:main'
        ],
    },
)
