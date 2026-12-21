from setuptools import find_packages, setup

package_name = 'robot_iekf'

setup(
    name=package_name,
    version='0.1.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            'share/' + package_name + '/launch',
            ['launch/iekf_shadow.launch.py', 'launch/iekf_active.launch.py'],
        ),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',
    description='2D IEKF odometry shadow node for the AMR',
    license='MIT',
    entry_points={
        'console_scripts': [
            'iekf_odom = robot_iekf.iekf_odom:main',
        ],
    },
)
