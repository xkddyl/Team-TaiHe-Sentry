from setuptools import setup
from glob import glob


package_name = "sentry_slam"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sentry Engineering",
    maintainer_email="local@example.invalid",
    description="V015 frame-level LiDAR-IMU-wheeled SLAM",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "preprocess = sentry_slam.preprocess:main",
            "slam = sentry_slam.slam_node:main",
        ]
    },
)

