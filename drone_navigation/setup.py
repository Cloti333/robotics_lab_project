from glob import glob
import os

from setuptools import find_packages, setup

package_name = "drone_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Quadcopter mapping and navigation in the depot: lidar slices for "
                "slam_toolbox / AMCL, layered 2D maps at fixed flight heights, a 3D voxel "
                "map, camera-coverage exploration and the Nav2 configuration.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "odom_tf = drone_navigation.odom_tf:main",
            "cloud_slicer = drone_navigation.cloud_slicer:main",
            "layer_mapper = drone_navigation.layer_mapper:main",
            "coverage_explorer = drone_navigation.coverage_explorer:main",
            "lidar_odom = drone_navigation.lidar_odom:main",
            "inertial_odom = drone_navigation.inertial_odom:main",
            "window_referee = drone_navigation.window_referee:main",
            "drift_trails = drone_navigation.drift_trails:main",
            "course_referee = drone_navigation.course_referee:main",
            "lifecycle_watchdog = drone_navigation.lifecycle_watchdog:main",
            "course_check = drone_navigation.course_check:main",
        ],
    },
)
