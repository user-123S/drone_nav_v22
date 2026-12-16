import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("drone_nav")
    default_params = os.path.join(pkg, "config", "params_v22.yaml")

    args = {
        "params_file": default_params,
        "waypoint_tolerance": "0.20",
        "safety_margin": "0.7",
        "max_speed": "0.7",
        "smoothing": "until_stable",
        "algorithm": "B",
        "experiment_name": "baseline",
        "log_dir": "~/drone_nav_logs",
        "use_sim_time": "true",
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    cfg = {k: LaunchConfiguration(k) for k in args}
    params = cfg["params_file"]
    sim_time = {"use_sim_time": cfg["use_sim_time"]}

    mission = Node(package="drone_nav", executable="mission_manager", name="mission_manager",
                   output="screen",
                   parameters=[params, sim_time,
                               {"waypoint_tolerance": cfg["waypoint_tolerance"]}])
    planner = Node(package="drone_nav", executable="planner", name="planner", output="screen",
                   parameters=[params, sim_time,
                               {"safety_margin": cfg["safety_margin"],
                                "smoothing": cfg["smoothing"],
                                "algorithm": cfg["algorithm"]}])
    follower = Node(package="drone_nav", executable="path_follower", name="path_follower",
                    output="screen",
                    parameters=[params, sim_time, {"max_speed": cfg["max_speed"]}])
    safety = Node(package="drone_nav", executable="safety_monitor", name="safety_monitor",
                  output="screen", parameters=[params, sim_time])
    logger = Node(package="drone_nav", executable="logger", name="logger", output="screen",
                  parameters=[params, sim_time,
                              {"experiment_name": cfg["experiment_name"],
                               "log_dir": cfg["log_dir"],
                               "waypoint_tolerance": cfg["waypoint_tolerance"],
                               "safety_margin": cfg["safety_margin"],
                               "max_speed": cfg["max_speed"],
                               "smoothing": cfg["smoothing"],
                               "algorithm": cfg["algorithm"]}])

    stop_all = RegisterEventHandler(OnProcessExit(target_action=logger,
                                                  on_exit=[EmitEvent(event=Shutdown())]))
    return LaunchDescription(decls + [safety, planner, follower, logger, mission, stop_all])
