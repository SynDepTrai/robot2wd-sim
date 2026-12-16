from setuptools import find_packages, setup

package_name = "robot2wd_apps"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/waypoints.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot2wd",
    maintainer_email="dev@robot2wd.local",
    description="Tuần tra waypoint và script đánh giá cho robot 2WD",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "patrol = robot2wd_apps.patrol:main",
        "eval_umbmark = robot2wd_apps.eval_umbmark:main",
        "eval_nav = robot2wd_apps.eval_nav:main",
        "eval_ekf_compare = robot2wd_apps.eval_ekf_compare:main",
        "eval_report = robot2wd_apps.report:main",
    ]},
)
