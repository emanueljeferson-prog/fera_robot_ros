from setuptools import find_packages, setup

package_name = "state_estimator"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="jefhxmn",
    maintainer_email="emanueljeferson@gmail.com",
    description="Python ROS 2 state estimator consuming robot sensor data.",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "state_estimator = state_estimator.state_estimator_node:main",
        ],
    },
)
