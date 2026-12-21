from setuptools import setup
from glob import glob
import os


package_name = 'robot_vision'


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],

    # Khai bao cac file can cai dat vao ROS 2
    data_files=[

        # Dang ky package voi ament index
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        # Cai dat package.xml
        (
            'share/' + package_name,
            ['package.xml']
        ),

        # Cai dat cac file launch
        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py')
        ),

        # Cai dat cac file cau hinh YAML
        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*.yaml')
        )
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='orangepi',
    maintainer_email='orangepi@example.com',

    description='Robot Vision using YOLO on Allwinner A733 NPU',
    license='Apache-2.0',

    # Dang ky chuong trinh thuc thi ROS 2
    entry_points={
        'console_scripts': [
            'vision_node = robot_vision.robot_vision:main'
        ]
    }
)
