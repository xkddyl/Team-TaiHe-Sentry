from setuptools import find_packages, setup


package_name = "sentry_fusion"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/v013_fusion.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sentry Integration",
    maintainer_email="local@example.invalid",
    description="V013 sensor synchronization and color point-cloud fusion",
    license="Proprietary-Local-Project",
    entry_points={
        "console_scripts": [
            "fusion_node = sentry_fusion.fusion_node:main",
            "sync_monitor = sentry_fusion.sync_monitor:main",
            "tf_timestamp_bridge = sentry_fusion.tf_timestamp_bridge:main",
        ],
    },
)
