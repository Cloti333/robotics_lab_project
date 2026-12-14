import math
import random

from delivery_mission.payload_scale import Scale


def run(scale, t, seconds, mass, acc=lambda t: 0.0, zero=0.07, tray=0.04):
    """Feeds both sensors with noise; returns the readings and the new time."""
    out = []
    for _ in range(int(seconds * 100)):
        t += 0.01
        g = 9.8 + acc(t)
        scale.on_acc(g + 0.04 + random.gauss(0, 0.03), 0.01)
        out.append(scale.on_force((tray + mass) * g + zero + random.gauss(0, 0.02), t, 0.01))
    return out, t


def test_weighs_the_cube_on_the_ground_and_in_flight():
    random.seed(1)
    scale = Scale()
    scale.tare(0.0)
    empty, t = run(scale, 0.0, 4, 0.0)
    assert empty[0] is None and abs(empty[-1]) < 0.002
    loaded, t = run(scale, t, 3, 0.05)
    assert abs(loaded[-1] - 0.05) < 0.002
    flying, t = run(scale, t, 10, 0.05, acc=lambda t: 3.0 * math.sin(2 * t))
    assert all(abs(m - 0.05) < 0.005 for m in flying)
    gone, t = run(scale, t, 3, 0.0)
    assert abs(gone[-1]) < 0.002
