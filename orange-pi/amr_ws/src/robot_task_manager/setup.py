
from setuptools import setup
from glob import glob
import os

package_name = 'robot_task_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='AMR Project',
    maintainer_email='noreply@example.invalid',
    description='AMR pallet task manager',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'task_manager=robot_task_manager.task_manager:main',
        ],
    },
)
