from glob import glob
from setuptools import find_packages, setup

package_name = "lise_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lise IHA Team",
    maintainer_email="team@lise-iha.local",
    description="Mission 1 figure-8 and Mission 2 scan/drop planners and deterministic FSM",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_fsm_node = lise_mission.mission_fsm_node:main",
        ],
    },
)
