from setuptools import find_packages, setup

package_name = "mcu_bridge"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=("tests",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    python_requires=">=3.12",
    zip_safe=False,
    maintainer="Kart maintainers",
    maintainer_email="maintainers@example.invalid",
    description="Jetson ROS 2 adapter for MCU telemetry over CAN (runtime pending).",
    license="TODO",
    entry_points={"console_scripts": []},
)
