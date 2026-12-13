from setuptools import find_packages, setup

PACKAGE = "godot_bridge"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Bridges between the Godot simulation's shared-memory IPC and ROS 2 topics (/clock, sensors, TF).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "clock_bridge = godot_bridge.clock_bridge:main",
            "camera_bridge = godot_bridge.camera_bridge:main",
            "imu_bridge = godot_bridge.imu_bridge:main",
            "lidar_bridge = godot_bridge.lidar_bridge:main",
            "tf_bridge = godot_bridge.tf_bridge:main",
            "channel_bridge = godot_bridge.channel_bridge:main"
        ],
    },
)
