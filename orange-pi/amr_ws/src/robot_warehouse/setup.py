from setuptools import setup
from glob import glob
import os

pkg='robot_warehouse'
setup(name=pkg,version='0.1.0',packages=[pkg],
    data_files=[('share/ament_index/resource_index/packages',['resource/'+pkg]),
      ('share/'+pkg,['package.xml']),
      ('share/'+pkg+'/config',glob('config/*.yaml'))],
    install_requires=['setuptools'],zip_safe=True,
    maintainer='AMR Project',maintainer_email='noreply@example.invalid',
    description='Single-source virtual warehouse geometry, layout, slot rules and markers.',license='Apache-2.0',
    entry_points={'console_scripts':[]})
