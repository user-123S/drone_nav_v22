import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("drone_nav")
    mission_args = ["waypoint_tolerance", "safety_margin", "max_speed", "smoothing",
                    "algorithm", "experiment_name", "log_dir"]
    defaults = {"waypoint_tolerance": "0.20", "safety_margin": "0.7", "max_speed": "0.7",
                "smoothing": "until_stable", "algorithm": "B",
                "experiment_name": "baseline", "log_dir": "~/drone_nav_logs"}
    decls = [DeclareLaunchArgument(k, default_value=defaults[k]) for k in mission_args]
    decls.append(DeclareLaunchArgument("mission_delay", default_value="25.0",
                                       description="с — час на старт SITL, EKF і SLAM"))
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(pkg, "launch", "sim.launch.py")))
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "mission.launch.py")),
        launch_arguments={k: LaunchConfiguration(k) for k in mission_args}.items())
    return LaunchDescription(decls + [
        sim,
        TimerAction(period=LaunchConfiguration("mission_delay"), actions=[mission]),
    ])
