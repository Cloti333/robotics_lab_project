"""The obstacle course must need a drone that changes height (true geometry, no ROS)."""

import os

import yaml

from drone_navigation.course_check import check

COURSE = os.path.join(os.path.dirname(__file__), "..", "..", "kuka_gazebo", "world",
                      "obstacle_course.yaml")


def test_course_needs_height_changes():
    with open(COURSE) as f:
        course = yaml.safe_load(f)
    ground, single, climbs = check(course, (21.8, 0.0), (2.6, 0.0), step=0.2)
    assert not ground
    assert single == []
    assert climbs
    assert all(w["z"] - w["h"] / 2 > 0.4 for w in course["openings"])  # none on the floor
