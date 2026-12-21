from setuptools import setup
pkg="robot_core"
setup(name=pkg,version="0.1.0",packages=[pkg],data_files=[("share/ament_index/resource_index/packages",["resource/"+pkg]),("share/"+pkg,["package.xml"])],install_requires=["setuptools"],zip_safe=True,maintainer="AMR Project",maintainer_email="noreply@example.invalid",description="Shared ROS-independent geometric and parsing helpers",license="Apache-2.0")
