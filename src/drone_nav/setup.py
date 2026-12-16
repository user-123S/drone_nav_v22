from glob import glob

from setuptools import find_packages, setup

package_name = "drone_nav"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Стронський Василь",
    maintainer_email="student@lpnu.ua",
    description="Автономна навігація БпЛА (курсовий проєкт, варіант 22)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager = drone_nav.nodes.mission_manager_node:main",
            "planner = drone_nav.nodes.planner_node:main",
            "path_follower = drone_nav.nodes.path_follower_node:main",
            "safety_monitor = drone_nav.nodes.safety_monitor_node:main",
            "logger = drone_nav.nodes.logger_node:main",
        ],
    },
)
