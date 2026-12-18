from glob import glob

from setuptools import find_packages, setup

package_name = "uav_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.rviz")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Oleksiv Maksym",
    maintainer_email="student@example.com",
    description="Автономна місія БПЛА (курсовий проєкт, варіант 12)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner_node = uav_mission.nodes.planner_node:main",
            "mission_node = uav_mission.nodes.mission_node:main",
        ],
    },
)
