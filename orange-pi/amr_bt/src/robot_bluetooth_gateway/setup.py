from setuptools import setup


package_name = "robot_bluetooth_gateway"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AMR project",
    maintainer_email="amr@example.com",
    description="AMR telemetry and supervised control gateway for Bluetooth Classic SPP.",
    license="Proprietary",
    entry_points={
        "console_scripts": ["gateway = robot_bluetooth_gateway.main:main"],
    },
)
