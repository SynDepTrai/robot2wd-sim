from setuptools import find_packages, setup

package_name = "robot2wd_description"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/robot_params.yaml"]),
        ("share/" + package_name + "/urdf", ["urdf/robot2wd.urdf.xacro"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot2wd",
    maintainer_email="dev@robot2wd.local",
    description="URDF và thông số robot 2WD",
    license="Apache-2.0",
    tests_require=["pytest"],
)
