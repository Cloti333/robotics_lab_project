from lifecycle_msgs.msg import State

from drone_navigation.lifecycle_watchdog import next_transition

NEW, READY, ACTIVE = (State.PRIMARY_STATE_UNCONFIGURED, State.PRIMARY_STATE_INACTIVE,
                      State.PRIMARY_STATE_ACTIVE)


def step(states):
    found = next_transition(states)
    return found and (found[0], found[1][1])


def test_configures_all_then_activates_in_order():
    assert step([READY, NEW]) == (1, "configure")
    assert step([READY, READY]) == (0, "activate")
    assert step([ACTIVE, READY]) == (1, "activate")


def test_leaves_the_rest_alone():
    assert step([ACTIVE, ACTIVE]) is None
    assert step([None, READY]) is None  # no answer yet
    assert step([State.TRANSITION_STATE_ACTIVATING, READY]) is None
