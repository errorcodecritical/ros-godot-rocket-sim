"""Launch the FlyMission guidance action server and attitude controller."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from rocket_sim_tools.paths import godot_physics_rate_hz


def generate_launch_description():
    site_path = Path(get_package_share_directory("rocket_bringup")) / "config" / "site.yaml"
    site = yaml.safe_load(site_path.read_text())["site"]
    common = {
        "msl_origin_m": float(site["msl_height_m"]),
        "state_topic": LaunchConfiguration("state_topic"),
    }
    return LaunchDescription([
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
        Node(package="rocket_guidance", executable="mission", output="screen", parameters=[common]),
        DeclareLaunchArgument("campaign", default_value="false",
                              description="true: start the operator for the Godot test campaign (rocket/monte_carlo.gd)"),
        Node(package="rocket_sim_tools", executable="campaign_operator", output="screen",
             parameters=[{"state_topic": LaunchConfiguration("state_topic")}],
             condition=IfCondition(LaunchConfiguration("campaign"))),
    ])
