from setuptools import setup

package_name = 'diffcar_bridge'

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
    description='ESP32-S3 <-> ROS2 bridge (UDP cmd/telemetry + MJPEG camera)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = diffcar_bridge.camera_node:main',
            'bridge_node = diffcar_bridge.bridge_node:main',
        ],
    },
)
