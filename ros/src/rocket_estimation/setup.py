from setuptools import find_packages, setup

PACKAGE = "rocket_estimation"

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
    description="Vehicle state estimation: truth oracle (M3) and error-state Kalman filter fusing IMU, GNSS, barometer, radar altimeter and pad pose (M5).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "estimator = rocket_estimation.estimator_node:main",
            "replay = rocket_estimation.replay:main",
        ],
    },
)
