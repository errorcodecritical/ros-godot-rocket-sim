from setuptools import find_packages, setup

PACKAGE = "rocket_control"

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
    description="Attitude and thrust control with actuator allocation to engines, gimbal, grid fins and RCS.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "controller = rocket_control.controller_node:main"
        ],
    },
)
