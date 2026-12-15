from setuptools import find_packages, setup

package_name = "ares_stair_climb"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/stair_climb.yaml"]),
        ("share/" + package_name + "/launch", ["launch/stair_climb.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="minight-rain",
    maintainer_email="minight-rain@example.com",
    description="Sensor-driven single-step stair climbing controller for the ARES BR robot.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "stair_climb_node = ares_stair_climb.stair_climb_node:main",
        ],
    },
)
