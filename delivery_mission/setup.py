from glob import glob
import os

from setuptools import find_packages, setup

package_name = "delivery_mission"


def tree(src, dst):
    """data_files entries for every file below src, installed under share/<pkg>/<dst>."""
    out = []
    for root, _dirs, files in os.walk(src):
        if files:
            rel = os.path.relpath(root, src)
            out.append((os.path.join("share", package_name, dst, rel),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ] + tree("models", "models"),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Delivery scenario: the quadcopter lands on the white cross found by its camera and the KUKA loads the cube on it.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "drone_mission = delivery_mission.drone_mission:main",
            "window_mission = delivery_mission.window_mission:main",
            "course_mission = delivery_mission.course_mission:main",
            "payload_scale = delivery_mission.payload_scale:main",
        ],
    },
)
