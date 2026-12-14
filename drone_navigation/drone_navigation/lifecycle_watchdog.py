"""Finishes the start-up of Nav2 nodes when their lifecycle manager is stuck.

While many nodes start together, the answer to a service call can get lost ("failed to send
response ... client will not receive response"). Nav2's lifecycle manager then waits for it for
ever, and the drone never takes off. This node only watches the states. When nothing has moved
in a group of nodes for `patience` seconds, it sends the next transition itself.

Parameters: groups (one string per lifecycle manager, with its nodes in order, full names
separated by spaces), patience [s, wall clock: the simulation may still be paused].
"""

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

NEXT = {State.PRIMARY_STATE_UNCONFIGURED: (Transition.TRANSITION_CONFIGURE, "configure"),
        State.PRIMARY_STATE_INACTIVE: (Transition.TRANSITION_ACTIVATE, "activate")}


def next_transition(states):
    """(index, transition) that the group needs next, or None: all active, or one is unknown or
    in the middle of a transition. Like the manager: configure all of them, then activate."""
    if any(s not in NEXT and s != State.PRIMARY_STATE_ACTIVE for s in states):
        return None
    for wanted in (State.PRIMARY_STATE_UNCONFIGURED, State.PRIMARY_STATE_INACTIVE):
        if wanted in states:
            return states.index(wanted), NEXT[wanted]
    return None


class Group:
    def __init__(self, node, names):
        self.names = names
        self.get = [node.create_client(GetState, f"{n}/get_state") for n in names]
        self.change = [node.create_client(ChangeState, f"{n}/change_state") for n in names]
        self.states = [None] * len(names)
        self.asked = [None] * len(names)  # (future, time) of the open question
        self.moved = time.monotonic()


class LifecycleWatchdog(Node):
    def __init__(self):
        super().__init__("lifecycle_watchdog")
        self.patience = float(self.declare_parameter("patience", 8.0).value)
        self.groups = [Group(self, g.split())
                       for g in self.declare_parameter("groups", [""]).value if g.split()]
        self.done = False
        self.create_timer(0.5, self.step, clock=rclpy.clock.Clock())  # wall clock

    def step(self):
        for group in self.groups:
            self.ask(group)
            transition = next_transition(group.states)
            if transition and time.monotonic() - group.moved > self.patience:
                index, (code, label) = transition
                self.get_logger().warning(
                    f"{group.names[index]}: start-up stuck, sending '{label}' again")
                request = ChangeState.Request()
                request.transition.id = code
                group.change[index].call_async(request)
                group.moved = time.monotonic()
        self.done = all(s == State.PRIMARY_STATE_ACTIVE for g in self.groups for s in g.states)

    def ask(self, group):
        for i, client in enumerate(group.get):
            if group.asked[i] is not None:
                future, since = group.asked[i]
                if future.done():
                    state = future.result().current_state.id
                    if state != group.states[i]:
                        group.states[i], group.moved = state, time.monotonic()
                elif time.monotonic() - since < 2.0:
                    continue
                else:  # this answer got lost too, or the node is busy with a transition
                    client.remove_pending_request(future)
                    group.states[i] = None
                group.asked[i] = None
            if client.service_is_ready():
                group.asked[i] = (client.call_async(GetState.Request()), time.monotonic())


def main():
    rclpy.init()
    node = LifecycleWatchdog()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
        if node.done:
            node.get_logger().info("All navigation nodes are active")
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
