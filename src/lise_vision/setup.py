from setuptools import find_packages, setup

package_name = "lise_vision"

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
    description="Single downward-camera square target detection, distractor rejection, and ground projection",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_node = lise_vision.vision_node:main",
        ],
    },
)
