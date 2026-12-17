from setuptools import setup

package_name = 'diffcar_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ICV Lab',
    maintainer_email='teacher@example.com',
    description='Lane detection, speed sign detection, obstacle fusion',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lane_node = diffcar_perception.lane_node:main',
            'sign_node = diffcar_perception.sign_node:main',
            'obstacle_node = diffcar_perception.obstacle_node:main',
        ],
    },
)
