from setuptools import find_packages, setup

PACKAGE = "rocket_sim_tools"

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
    description="Development tools for the rocket simulation: sensor dashboard, recorder and recording checks.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "dashboard = rocket_sim_tools.dashboard:main",
            "record = rocket_sim_tools.recorder:main",
            "check = rocket_sim_tools.checks.cli:main",
            "actuator_test = rocket_sim_tools.actuator_test:main",
            "make_pad = rocket_sim_tools.make_pad:main",
            "campaign_operator = rocket_sim_tools.campaign_operator:main",
            "campaign_report = rocket_sim_tools.campaign_report:main"
        ],
    },
)
