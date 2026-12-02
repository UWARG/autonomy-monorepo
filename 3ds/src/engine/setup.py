from setuptools import find_packages, setup

package_name = "engine"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{package_name}"],
        ),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", ["config/geofence.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="WARG Autonomy Subteam",
    maintainer_email="uwarg@uwaterloo.ca",
    description="Behavior-tree mission manager for 3DS and its support nodes.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "manager = engine.manager:main",
            "heartbeat = engine.heartbeat_node:main",
            "safety_monitor = engine.safety_monitor_node:main",
        ],
    },
)
