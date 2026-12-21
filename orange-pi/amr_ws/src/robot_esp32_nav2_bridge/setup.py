from setuptools import setup
from glob import glob

package_name = 'robot_esp32_nav2_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
         glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr',
    maintainer_email='amr@localhost',
    description='ESP32 V10 Nav2 serial bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge = robot_esp32_nav2_bridge.bridge_node:main',
            'motion_goal = robot_esp32_nav2_bridge.motion_goal_node:main',
        ],
    },
)
