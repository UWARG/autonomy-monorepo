from setuptools import find_packages, setup


package_name = "obstacle_spoofer"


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
        (f"share/{package_name}/config", ["config/default.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="WARG Autonomy Subteam",
    maintainer_email="uwarg@uwaterloo.ca",
    description="SITL-only node that publishes fake obstacles from a scenario file.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "obstacle_spoofer = obstacle_spoofer.obstacle_spoofer_node:main",
        ],
    },
)
