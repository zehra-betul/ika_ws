#!/usr/bin/env python3
"""
Lifecycle starter: configures and activates the given lifecycle nodes one after another.

It replaces nav2_lifecycle_manager in the race launch files. That manager waits for the
answer of a lifecycle service call without a timeout. On a busy computer Fast DDS sometimes
drops the answer, and then the manager hangs for good: /map is never published, and AMCL,
Nav2 and RViz wait for it forever.

This node never trusts a single answer. It asks every node for its current state and
repeats a request that did not arrive. When all nodes are active it says so and exits.
"""

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter


ANSWER_TIMEOUT = 2.0    # [s] wait this long for one answer, then ask again
REPORT_PERIOD = 5.0     # [s] how often a node that is still missing is reported
MAX_FAILURES = 5        # give up when a node refuses the same transition this often

# Current state -> (transition that leads to ACTIVE, its name)
NEXT_STEP = {
    State.PRIMARY_STATE_UNCONFIGURED: (Transition.TRANSITION_CONFIGURE, 'configure'),
    State.PRIMARY_STATE_INACTIVE: (Transition.TRANSITION_ACTIVATE, 'activate'),
}


class LifecycleStarter(Node):

    def __init__(self):
        super().__init__('lifecycle_starter')
        self.declare_parameter('node_names', Parameter.Type.STRING_ARRAY)
        self.node_names = self.get_parameter('node_names').value
        self.ready_message = self.declare_parameter(
            'ready_message', 'All nodes are active.').value

    def call(self, client, request):
        """Answer of a service, or None if it did not come in time."""
        if not client.wait_for_service(timeout_sec=ANSWER_TIMEOUT):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=ANSWER_TIMEOUT)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def activate(self, name):
        """Bring one node to the ACTIVE state; False if it refuses."""
        get_state = self.create_client(GetState, f'{name}/get_state')
        change_state = self.create_client(ChangeState, f'{name}/change_state')
        failures = 0
        last_state = None
        last_report = time.monotonic()

        while rclpy.ok():
            answer = self.call(get_state, GetState.Request())
            state = answer.current_state.id if answer is not None else None

            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'{name} is active.')
                return True
            if state == State.PRIMARY_STATE_FINALIZED:
                self.get_logger().error(f'{name} has shut down, see its error above.')
                return False

            if state in NEXT_STEP:
                transition, label = NEXT_STEP[state]
                # The same state again: the last request failed or did not arrive
                failures = failures + 1 if state == last_state else 0
                if failures >= MAX_FAILURES:
                    self.get_logger().error(f'{name} does not {label}, see its error above.')
                    return False
                if failures:
                    self.get_logger().warn(f'{name}: trying to {label} again.')
                    time.sleep(1.0)
                last_state = state
                request = ChangeState.Request()
                request.transition.id = transition
                # The answer may get lost, so the next get_state decides
                self.call(change_state, request)
                continue

            # Not started yet, or busy with a transition
            if time.monotonic() - last_report > REPORT_PERIOD:
                self.get_logger().info(f'Waiting for {name}...')
                last_report = time.monotonic()
            time.sleep(0.2)
        return False

    def run(self):
        for name in self.node_names:
            if not self.activate(name):
                if rclpy.ok():
                    self.get_logger().error(f'Startup stopped at {name}.')
                return
        self.get_logger().info(f'>>> {self.ready_message} <<<')


def main(args=None):
    rclpy.init(args=args)
    node = LifecycleStarter()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()