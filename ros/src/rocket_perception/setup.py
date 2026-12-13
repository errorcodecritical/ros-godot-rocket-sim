import os

from setuptools import find_packages, setup

# the pad layout lives with the pad scene (maps/landing_pad, `pixi run make-pad`)
LAYOUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "maps", "landing_pad", "pad_layout.json")

PACKAGE = "rocket_perception"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"] + ([os.path.relpath(LAYOUT)] if os.path.exists(LAYOUT) else [])),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Vision for landing: ArUco landing-pad detection and pad pose estimation (milestone M5).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "pad_pose = rocket_perception.pad_pose_node:main",
        ],
    },
)
