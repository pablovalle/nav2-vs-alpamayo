import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_knowledge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_knowledge']),
        ('share/rcpt_knowledge', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='University information chatbot (RAG), local or cloud backend',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'knowledge_node = rcpt_knowledge.node:main'
        ],
    },
)
