from setuptools import find_packages, setup

package_name = "robot2wd_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/station_tags_sim.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot2wd",
    maintainer_email="dev@robot2wd.local",
    description="HuskyLens cho robot 2WD",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "huskylens_node = robot2wd_vision.huskylens_node:main",
        "huskylens_sim = robot2wd_vision.huskylens_sim:main",
    ]},
)
