import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_tts'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_tts']),
        ('share/rcpt_tts', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Text-to-speech node',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tts_node = rcpt_tts.node:main'
        ],
    },
)
