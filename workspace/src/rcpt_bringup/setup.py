import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rcpt_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_bringup']),
        ('share/rcpt_bringup', ['package.xml']),
        (os.path.join('share', 'rcpt_bringup', 'launch'), [f for f in glob('launch/*') if os.path.isfile(f)]),  # not __pycache__/
        (os.path.join('share', 'rcpt_bringup', 'config'), [f for f in glob('config/*') if os.path.isfile(f)]),
        (os.path.join('share', 'rcpt_bringup', 'maps'), [f for f in glob('maps/*') if os.path.isfile(f)]),
        (os.path.join('share', 'rcpt_bringup', 'rviz'), glob('rviz/*.rviz')),
    ] + [  # one folder per mapped area (maps/g1_lab/, maps/g1_<area>/, ...)
        (os.path.join('share', 'rcpt_bringup', d), [f for f in glob(d + '/*') if os.path.isfile(f)])
        for d in glob('maps/*/')
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sebastian',
    maintainer_email='i@sebz.me',
    description='Launch files, parameters and maps',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'demo_cli = rcpt_bringup.demo_cli:main',
        ],
    },
)
