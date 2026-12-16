import os
from glob import glob

from setuptools import find_packages, setup

package_name = "robot2wd_bringup"


def files(pattern):
    return [f for f in glob(pattern) if os.path.isfile(f)]


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", files("launch/*.py")),
        ("share/" + package_name + "/worlds", files("worlds/*.sdf")),
        ("share/" + package_name + "/config", files("config/*.yaml")),
        ("share/" + package_name + "/maps", files("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot2wd",
    maintainer_email="dev@robot2wd.local",
    description="Launch và config cho robot 2WD",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "odom_noise = robot2wd_bringup.odom_noise:main",
        "wheel_limiter = robot2wd_bringup.wheel_limit:main",
    ]},
)
