from glob import glob

from setuptools import setup

name = 'rcpt_mujoco'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    package_data={name: ['ROCKETBOX_LICENSE.txt']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rcpt_mujoco']),
        ('share/rcpt_mujoco', ['package.xml']),
        ('share/rcpt_mujoco/launch', ['launch/mujoco.launch.py']),
        ('share/rcpt_mujoco/config', ['config/validation_floor.yaml', 'config/validation_site.yaml',
                                     'config/metamorphic_floor.yaml', 'config/metamorphic_site.yaml',
                                     'config/g1_mainfloor_layout.yaml', 'config/go2.yaml', 'config/nav2_go2.yaml']),
        ('share/rcpt_mujoco/scenes/textures', sorted(glob('scenes/textures/*.png')) + ['scenes/textures/PROVENANCE.md']),
        ('share/rcpt_mujoco/scenes', ['scenes/planar_g1.xml']),
        ('share/rcpt_mujoco/scenes/go2', sorted(glob('scenes/go2/*.*'))),
        ('share/rcpt_mujoco/scenes/go2/assets', sorted(glob('scenes/go2/assets/*'))),
        ('share/rcpt_mujoco/policies/go2', sorted(glob('policies/go2/*'))),
    ],
    install_requires=['setuptools'],
    description='MuJoCo navigation simulation for the receptionist workspace',
    license='TODO',
    entry_points={'console_scripts': [
        'simulator = rcpt_mujoco.node:main',
        'go2_people_tracker = rcpt_mujoco.go2_people:main',
        'validate = rcpt_mujoco.validate:main',
        'run_suite = rcpt_mujoco.suite_runner:main',
        'generate_suite = rcpt_mujoco.generation_runner:main',
        'run_metamorphic = rcpt_mujoco.metamorphic_runner:main',
    ]},
)
