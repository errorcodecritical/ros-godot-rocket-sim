from setuptools import find_packages, setup

PACKAGE = "rocket_common"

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
    description="Shared definitions for the rocket stack: actuator layout and geodesy.",
    license="MIT",
    entry_points={
        "console_scripts": [

        ],
    },
)
