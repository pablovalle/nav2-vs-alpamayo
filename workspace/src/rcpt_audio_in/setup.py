import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_audio_in'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_audio_in']),
        ('share/rcpt_audio_in', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Microphone capture, wake word (KWS) gate and VAD end-of-speech segmentation',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'audio_in_node = rcpt_audio_in.node:main'
        ],
    },
)
