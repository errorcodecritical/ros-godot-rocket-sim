from setuptools import find_packages, setup

PACKAGE = "rocket_guidance"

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
    description="Mission sequencing (FlyMission action) and trajectory guidance: ascent, boostback, entry and convex powered-descent landing guidance.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "hop = rocket_guidance.hop_node:main",
            "mission = rocket_guidance.mission_node:main"
        ],
    },
)
