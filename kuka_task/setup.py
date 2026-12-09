from glob import glob
import os

from setuptools import find_packages, setup

package_name = "kuka_task"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Vision-guided pick of the red cube with the KUKA KR70.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "pick_cube = kuka_task.pick_cube:main",
            "load_drone = kuka_task.load_drone:main",
        ],
    },
)
