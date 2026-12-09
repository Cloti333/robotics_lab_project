from glob import glob
import os

from setuptools import find_packages, setup


package_name = "kuka_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="root",
    maintainer_email="rz.samar.kale@gmail.com",
    description="Red cube detection and tabletop position estimation for the KUKA Gazebo simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "detect_cube = kuka_vision.detect_cube:main",
            "detect_gripper = kuka_vision.detect_gripper:main",
        ],
    },
)
