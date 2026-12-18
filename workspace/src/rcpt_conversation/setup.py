import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_conversation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_conversation']),
        ('share/rcpt_conversation', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='LLM conversation backend (OpenAI-compatible chat API) for what the fixed-phrase dialogue cannot answer',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'conversation_node = rcpt_conversation.node:main'
        ],
    },
)
