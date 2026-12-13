"""Fly a hop: controller + hop guidance (start `pixi run sim` and Godot first).

    ros2 launch rocket_bringup hop.launch.py                       # 100 m apex
    ros2 launch rocket_bringup hop.launch.py apex_height_m:=300
    pixi run hop apex_height_m:=200

State: ground truth (/ground_truth/odom), or the ESKF with estimate:=true (M5).
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from rocket_sim_tools.paths import godot_physics_rate_hz
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    site = yaml.safe_load((Path(get_package_share_directory("rocket_bringup")) / "config" / "site.yaml")
                          .read_text())["site"]
    state = LaunchConfiguration("state_topic")
    common = {"msl_origin_m": float(site["msl_height_m"]), "state_topic": state}
    return LaunchDescription([
        DeclareLaunchArgument("apex_height_m", default_value="100.0",
                              description="Height of the foot pads above the pad at apex [m]"),
        DeclareLaunchArgument("estimate", default_value="false",
                              description="true: start the ESKF and fly on /odometry/filtered"),
        DeclareLaunchArgument("state_topic", default_value=PythonExpression(
            ["'/odometry/filtered' if '", LaunchConfiguration("estimate"), "' == 'true' else '/ground_truth/odom'"]),
                              description="nav_msgs/Odometry the flight software flies on"),
        Node(package="rocket_estimation", executable="estimator", output="screen",
             parameters=[{"physics_rate_hz": godot_physics_rate_hz()}],
             condition=IfCondition(LaunchConfiguration("estimate"))),
        Node(package="rocket_perception", executable="pad_pose", output="screen",
             condition=IfCondition(LaunchConfiguration("estimate"))),
        Node(package="rocket_control", executable="controller", output="screen", parameters=[common]),
        DeclareLaunchArgument("campaign", default_value="false",
                              description="true: fly a hop for every hop request of the Godot tests (rocket/monte_carlo.gd)"),
        Node(package="rocket_guidance", executable="hop", output="screen", parameters=[common, {
            "apex_height_m": ParameterValue(LaunchConfiguration("apex_height_m"), value_type=float),
            "on_request": ParameterValue(LaunchConfiguration("campaign"), value_type=bool)}]),
    ])
