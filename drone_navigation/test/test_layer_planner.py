"""Offline tests of the multi-height route planner (no ROS needed): python3 -m pytest."""

import numpy as np
from drone_navigation.common import GridSpec, path_length
from drone_navigation.layer_planner import fill_layers, plan_route

HEIGHTS = [0.9, 1.9, 2.9]
SPEC = GridSpec(0.0, 0.0, 12.0, 6.0, 0.1)


def world(*blocked):
    """Layers with a 1 m thick wall (x 5.5..6.5) over the whole width; `blocked` lists
    (layer, y_from, y_to) pieces of that wall."""
    layers = [np.zeros(SPEC.shape, dtype=bool) for _ in HEIGHTS]
    for i, y0, y1 in blocked:
        layers[i][int(y0 * 10):int(y1 * 10), 55:65] = True
    return layers


def add_low_boxes(layers, upto):
    """Rows of boxes before and after the wall: the low layers are only usable near it."""
    for i in range(upto + 1):
        layers[i][:, 28:34] = layers[i][:, 86:92] = True
    return layers


def route(layers, free=None, z0=2.9, z1=2.9):
    return plan_route(fill_layers(layers, free), HEIGHTS, 0.5, SPEC, (2.0, 3.0), z0,
                      (10.0, 3.0), z1, 0.45,
                      overhead=[np.any(layers[i + 1:], axis=0) if i < 2
                                else np.zeros(SPEC.shape, bool) for i in range(3)])


def used(result):
    out = []
    for layer, _ in result["segments"]:
        if not out or out[-1] != layer:
            out.append(layer)
    return out


def seen_free():
    return [np.ones(SPEC.shape, dtype=bool) for _ in HEIGHTS]


def test_descend_pass_climb():
    layers = add_low_boxes(world((1, 0, 6), (2, 0, 6)), 1)
    result = route(layers, seen_free())
    layers_used = used(result)  # may stop briefly at layer 1 on the way
    assert layers_used[0] == 2 and 0 in layers_used and layers_used[-1] == 2
    assert result["climbs"] == 4


def test_gap_in_the_middle_layer():
    layers = world((0, 0, 6), (2, 0, 6), (1, 0, 2), (1, 4, 6))
    layers = add_low_boxes(layers, 1)
    result = route(layers, seen_free())
    assert used(result) == [2, 1, 2]
    # through the middle of the 2 m gap, with the robot radius to spare
    for layer, points in result["segments"]:
        for x, y in points:
            if 5.5 <= x <= 6.5:
                assert layer == 1 and 2.45 <= y <= 3.55


def test_unseen_gap_is_not_used():
    layers = world((2, 0, 6))
    assert route(layers) is None
    free = seen_free()
    free[0][:, 55:65] = free[1][:, 55:65] = False
    assert route(layers, free) is None


def test_stays_level_when_the_way_is_free():
    result = route(world(), seen_free())
    assert used(result) == [2] and result["climbs"] == 0 and len(result["segments"]) == 1


def test_small_detour_beats_a_height_change():
    layers = world((2, 2.0, 6))
    assert used(route(layers, seen_free())) == [2]


def test_no_route():
    assert route(world((0, 0, 6), (1, 0, 6), (2, 0, 6)), seen_free()) is None


def test_too_narrow_gap():
    assert route(world((0, 0, 6), (2, 0, 6), (1, 0, 2.7), (1, 3.3, 6)), seen_free()) is None


def test_staying_low_is_allowed():
    """Without the boxes it is cheaper to descend once, at the start."""
    assert used(route(world((1, 0, 6), (2, 0, 6)), seen_free())) == [0]


def test_passage_is_its_own_segment():
    result = route(world((0, 0, 6), (2, 0, 6), (1, 0, 2), (1, 4, 6)), seen_free())
    ends = [points[-1][0] for _, points in result["segments"]]
    assert len(ends) == 3 and 4.8 < ends[0] < 5.5 and 6.5 < ends[1] < 7.2


def test_five_heights():
    """Any number of layers: gap only at 1.9 m, low boxes before and after it."""
    heights = [0.9, 1.4, 1.9, 2.4, 2.9]
    layers = [np.zeros(SPEC.shape, dtype=bool) for _ in heights]
    for i in (0, 1, 3, 4):
        layers[i][:, 55:65] = True
    layers[2][:20, 55:65] = layers[2][40:, 55:65] = True
    for i in (0, 1, 2):
        layers[i][:, 28:34] = layers[i][:, 86:92] = True
    free = [np.ones(SPEC.shape, dtype=bool) for _ in heights]
    result = plan_route(fill_layers(layers, free), heights, 0.5, SPEC, (2.0, 3.0), 2.9,
                        (10.0, 3.0), 2.9, 0.45, climb_weight=1.0, change_penalty=0.0)
    layers_used = used(result)
    assert layers_used[0] >= 3 and 2 in layers_used and layers_used[-1] >= 3


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 6)]) == 7.0 and path_length([(1, 1)]) == 0.0


def test_connected():
    from drone_navigation.layer_planner import connected
    closed, gap = world((0, 0, 6))[0], world((0, 0, 2), (0, 4, 6))[0]
    assert not connected(closed, SPEC, (2.0, 3.0), (10.0, 3.0), 0.45)
    assert connected(gap, SPEC, (2.0, 3.0), (10.0, 3.0), 0.45)
    narrow = world((0, 0, 2.7), (0, 3.4, 6))[0]  # 0.7 m: too narrow for a radius of 0.45
    assert not connected(narrow, SPEC, (2.0, 3.0), (10.0, 3.0), 0.45)
