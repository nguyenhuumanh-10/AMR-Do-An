from setuptools import setup
package_name = 'robot_base_io'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                  ('share/'+package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='AMR Project', maintainer_email='noreply@example.invalid',
      description='ESP32 status and actuator feedback behaviors', license='Apache-2.0')
