import os
from glob import glob

from setuptools import setup

package_name = 'diffcar_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ICV Lab',
    maintainer_email='teacher@example.com',
    description='Line following, mission state machine, launch files',
    license='MIT',
    entry_points={
        'console_scripts': [
            'line_follow_node = diffcar_bringup.line_follow_node:main',
            'mission_node = diffcar_bringup.mission_node:main',
        ],
    },
)
