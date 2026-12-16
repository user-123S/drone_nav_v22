import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def sitl_defaults() -> str:
    sitl = os.path.join(get_package_share_directory("ardupilot_sitl"), "config",
                        "default_params")
    slam = os.path.join(get_package_share_directory("drone_nav"), "config",
                        "ardupilot_slam.parm")
    files = [os.path.join(sitl, f) for f in
             ("copter.parm", "gazebo-iris.parm", "dds_udp.parm", "dds_use_ns.parm")]
    return ",".join(files + [slam])


def generate_launch_description():
    sim_launch = os.path.join(get_package_share_directory("ardupilot_gz_bringup"),
                              "launch", "iris_maze.launch.py")
    slam_launch = os.path.join(get_package_share_directory("ardupilot_cartographer"),
                               "launch", "cartographer.launch.py")
    ap_prefix = LaunchConfiguration("ap_prefix")
    tf_relay = Node(package="topic_tools", executable="relay", name="tf_to_ardupilot",
                    arguments=["/tf", PythonExpression(["'", ap_prefix, "' + '/tf'"])],
                    output="log")
    rviz = Node(package="rviz2", executable="rviz2", output="log",
                arguments=["-d", os.path.join(get_package_share_directory("drone_nav"),
                                              "config", "drone_nav.rviz")],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("drone_nav_rviz")))
    return LaunchDescription([
        DeclareLaunchArgument("lidar_dim", default_value="2"),
        DeclareLaunchArgument("slam_delay", default_value="8.0"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        SetLaunchConfiguration("drone_nav_rviz", LaunchConfiguration("rviz")),
        DeclareLaunchArgument("ap_prefix", default_value="/ap/v1"),
        DeclareLaunchArgument("defaults", default_value=sitl_defaults()),
        DeclareLaunchArgument("spawn_x", default_value="8.2"),
        DeclareLaunchArgument("spawn_y", default_value="1.4"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={"x": LaunchConfiguration("spawn_x"),
                              "y": LaunchConfiguration("spawn_y"),
                              "lidar_dim": LaunchConfiguration("lidar_dim"),
                              "defaults": LaunchConfiguration("defaults"),
                              "use_gz_sim_gui": LaunchConfiguration("gui"),
                              "use_gz_tf": "false",
                              "rviz": "false"}.items()),
        TimerAction(period=LaunchConfiguration("slam_delay"), actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(slam_launch),
                                     launch_arguments={"rviz": "false"}.items()),
            tf_relay,
            rviz,
        ]),
    ])
