"""Launch the Godot <-> ROS 2 bridge for the rocket-lander simulation.

    ros2 launch rocket_bringup sim.launch.py                 # bridges + robot_state_publisher
    ros2 launch rocket_bringup sim.launch.py rviz:=true plots:=true
    ros2 launch rocket_bringup sim.launch.py lidar:=false sensor_qos:=best_effort

Or via pixi: `pixi run sim`, `pixi run sim-gui` (extra args are appended).
Start Godot before or after: every bridge discovers the running game through
the shared-memory registry and follows streams as they appear and disappear.
Ctrl-C stops every process started here.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _bridge(name, executable, extra_args=(), enabled=None):
    """One godot_bridge node, switched on/off by the launch argument `enabled or name`."""
    return Node(
        package="godot_bridge",
        executable=executable,
        arguments=["--shm-dir", LaunchConfiguration("shm_dir"), *extra_args],
        output="screen",
        condition=IfCondition(LaunchConfiguration(enabled or name)),
    )


def generate_launch_description():
    sim_time = {"use_sim_time": True}
    default_urdf = PathJoinSubstitution(
        [FindPackageShare("rocket_description"), "urdf", "rocket_lander.urdf"])

    arguments = [
        DeclareLaunchArgument("shm_dir", default_value="/dev/shm",
                              description="Directory holding the POSIX shared-memory segments"),
        DeclareLaunchArgument("sensor_qos", default_value="reliable",
                              choices=["reliable", "best_effort"],
                              description="QoS reliability for camera, LiDAR and IMU topics"),
        DeclareLaunchArgument("clock_poll_hz", default_value="100.0",
                              description="Polling rate of the /clock bridge"),
        DeclareLaunchArgument("tf_publish_hz", default_value="30.0",
                              description="Godot->ROS TF polling rate"),
        DeclareLaunchArgument("urdf", default_value=default_urdf,
                              description="URDF or xacro file for robot_state_publisher"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("imu", default_value="true"),
        DeclareLaunchArgument("clock", default_value="true"),
        DeclareLaunchArgument("tf", default_value="true"),
        DeclareLaunchArgument("channel", default_value="true",
                              description="Channel bridge: /joint_states, /actuator_state from Godot; "
                                          "/actuator_command to Godot"),
        DeclareLaunchArgument("truth_tf", default_value="true", choices=["true", "false"],
                              description="Broadcast ground truth as the map -> base_link transform "
                                          "(turn off once an estimator publishes it)"),
        DeclareLaunchArgument("tf_direction", default_value="godot_to_ros",
                              choices=["godot_to_ros", "both", "ros_to_godot"],
                              description="TF bridge direction (ros_to_godot feeds TfSubscriberROS nodes)"),
        DeclareLaunchArgument("robot_state_publisher", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2"),
        DeclareLaunchArgument("plots", default_value="false",
                              description="Open the sensor dashboard (IMU/camera/LiDAR/clock plots)"),
        DeclareLaunchArgument("plot_window", default_value="10.0",
                              description="Seconds of history in the dashboard's time plots"),
    ]

    qos = ["--qos", LaunchConfiguration("sensor_qos")]
    bridges = [
        _bridge("camera", "camera_bridge", qos),
        _bridge("lidar", "lidar_bridge", qos),
        _bridge("imu", "imu_bridge", qos),
        _bridge("clock", "clock_bridge", ["--poll-hz", LaunchConfiguration("clock_poll_hz")]),
        _bridge("tf", "tf_bridge", ["--publish-hz", LaunchConfiguration("tf_publish_hz"),
                                    "--direction", LaunchConfiguration("tf_direction")]),
        _bridge("channel", "channel_bridge", [PythonExpression(
            ["'--truth-tf' if '", LaunchConfiguration("truth_tf"), "' == 'true' else '--no-truth-tf'"])]),
    ]

    dashboard = Node(
        package="rocket_sim_tools",
        executable="dashboard",
        arguments=["--window", LaunchConfiguration("plot_window")],
        output="screen",
        condition=IfCondition(LaunchConfiguration("plots")),
    )

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("urdf")]), value_type=str
    )
    ros_nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}, sim_time],
            output="screen",
            condition=IfCondition(LaunchConfiguration("robot_state_publisher")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            # landing debug view: vehicle, estimate, pad layout + seen markers, pad fix, ArUco detections
            arguments=["-d", PathJoinSubstitution([FindPackageShare("rocket_bringup"), "config", "landing_debug.rviz"])],
            parameters=[sim_time],
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]

    return LaunchDescription(arguments + bridges + [dashboard] + ros_nodes)
