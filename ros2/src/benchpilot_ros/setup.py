from glob import glob

from setuptools import find_packages, setup

package_name = "benchpilot_ros"

setup(
    name=package_name,
    version="0.7.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="BenchPilot",
    maintainer_email="todo@todo.todo",
    description="BenchPilot's simulated workcell and plan scheduler as ROS 2 nodes",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "workcell = benchpilot_ros.workcell_node:main",
            "scheduler = benchpilot_ros.scheduler_node:entry",
        ],
    },
)
