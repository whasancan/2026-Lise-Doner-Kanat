from setuptools import find_packages, setup

package_name = "lise_flight_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lise IHA Team",
    maintainer_email="team@lise-iha.local",
    description="ArduCopter MAVLink (pymavlink) ROS 2 bridge for Liseler Arasi Doner Kanat UAV",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mavlink_bridge_node = lise_flight_bridge.mavlink_bridge_node:main",
        ],
    },
)
