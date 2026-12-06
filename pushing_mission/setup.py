from glob import glob

from setuptools import find_packages, setup

package_name = 'pushing_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sila',
    maintainer_email='sila@todo.todo',
    description='Camera cube detection and autonomous cube-pushing mission',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'cube_detector = pushing_mission.cube_detector_node:main',
            'mission = pushing_mission.mission_node:main',
            'referee = pushing_mission.referee_node:main',
        ],
    },
)
