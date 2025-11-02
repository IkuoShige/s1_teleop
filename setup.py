from setuptools import setup, find_packages
import os
from glob import glob

package_name = 's1_teleop'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoboMaster S1 Developer',
    maintainer_email='user@example.com',
    description='Teleoperation package for RoboMaster S1 mobile robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            's1_joystick_teleop = s1_teleop.joystick_teleop_node:main',
            's1_keyboard_teleop = s1_teleop.keyboard_teleop_node:main',
        ],
    },
)
