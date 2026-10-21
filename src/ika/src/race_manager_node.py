#!/usr/bin/env python3
"""
Race manager: starts the race, watches the finish line and announces the result.

1. Waits until every robot is localized and its Nav2 is ready.
2. Optionally gives every robot a random top speed (Nav2 speed limit, in percent of
   the tuned maximum), so the robots are not exactly equal.
3. Counts down and sends the robots the finish goal one after another, start_interval
   seconds apart in a random order, so they do not block each other at the start.
4. Follows the robots with TF (map -> <robot>/base_footprint). A robot has finished
   when its center crosses the finish line. The winner keeps driving to the goal; every
   other robot is stopped right after the line, so it does not run into the winner.
5. A robot whose navigation gives up on the way (for example after waiting behind the
   other robot for too long) gets its goal again, up to max_retries times.
6. Prints the result and exits.

Run it once the race system is up (both "Managed nodes are active"):
    ros2 run ika race_manager_node.py --ros-args -p use_sim_time:=true
"""

import math
import os
import random

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


WAITING = 'WAITING'
COUNTDOWN = 'COUNTDOWN'
RACING = 'RACING'
DONE = 'DONE'

STEP_PERIOD = 0.1  # [s]


def quaternion_from_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def crossed_finish_line(x, y, line):
    """True when a robot center (x, y) is past the finish line.

    The line runs across the finish corridor at y = line['y'] between x_min and x_max;
    the robots drive toward -y, and the corridor beyond the line is a dead end.
    """
    return y <= line['y'] and line['x_min'] <= x <= line['x_max']


class Racer:
    """State of one robot during the race."""

    def __init__(self, name, client):
        self.name = name
        self.client = client
        self.goal_handle = None
        self.goal_pending = False
        self.speed_percent = 100.0
        self.finish_time = None   # seconds after the start
        self.place = None
        self.reached_goal = False
        self.stopped = False      # stopped after the line (not the winner)
        self.retries = 0
        self.dnf_reason = None
        self.release_delay = 0.0  # seconds after GO when this robot gets its goal
        self.released = False


class RaceManager(Node):

    def __init__(self):
        super().__init__('race_manager')

        default_config = os.path.join(
            get_package_share_directory('ika'), 'config', 'race.yaml')
        race_config = self.declare_parameter('race_config', default_config).value
        self.countdown = self.declare_parameter('countdown', 3.0).value
        # Side by side, both robots head for the same lane at once and block each other.
        # They are released one after another in a random order, this many seconds apart.
        self.start_interval = self.declare_parameter('start_interval', 2.0).value
        self.random_speed = self.declare_parameter('random_speed', True).value
        self.speed_min = self.declare_parameter('speed_min_percent', 85.0).value
        self.speed_max = self.declare_parameter('speed_max_percent', 100.0).value
        self.max_retries = self.declare_parameter('max_retries', 5).value
        self.race_timeout = self.declare_parameter('race_timeout', 600.0).value

        with open(race_config) as f:
            race = yaml.safe_load(f)
        self.finish_line = race['finish']['line']
        self.finish_goal = race['finish']['goal']

        self.racers = []
        self.speed_pubs = {}
        for robot in race['robots']:
            name = robot['name']
            client = ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose')
            self.racers.append(Racer(name, client))
            self.speed_pubs[name] = self.create_publisher(SpeedLimit, f'/{name}/speed_limit', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = WAITING
        self.state_since = self.get_clock().now()
        self.start_time = None
        self.last_count = None
        self.last_speed_publish = None
        self.done = False

        self.create_timer(STEP_PERIOD, self.step)
        self.get_logger().info(
            f'Race manager ready, racers: {[r.name for r in self.racers]}. '
            'Waiting for localization and Nav2...')

    # ------------------------------------------------------------------ helpers

    def seconds_since(self, stamp):
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def race_time(self):
        return self.seconds_since(self.start_time)

    def robot_position(self, name):
        try:
            tf = self.tf_buffer.lookup_transform('map', f'{name}/base_footprint', Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def finish_goal_msg(self):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(self.finish_goal['x'])
        goal.pose.pose.position.y = float(self.finish_goal['y'])
        qz, qw = quaternion_from_yaw(float(self.finish_goal['yaw']))
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        return goal

    def publish_speed_limits(self):
        for racer in self.racers:
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.percentage = True
            msg.speed_limit = racer.speed_percent
            self.speed_pubs[racer.name].publish(msg)

    # ------------------------------------------------------------------ goals

    def send_goal(self, racer):
        racer.goal_pending = True
        future = racer.client.send_goal_async(self.finish_goal_msg())
        future.add_done_callback(lambda f, r=racer: self.goal_response(r, f))

    def goal_response(self, racer, future):
        racer.goal_pending = False
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f'{racer.name}: goal rejected.')
            self.handle_failure(racer, 'goal rejected')
            return
        racer.goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(
            lambda f, r=racer, h=goal_handle: self.goal_result(r, h, f))

    def goal_result(self, racer, goal_handle, future):
        if goal_handle is not racer.goal_handle:
            return  # result of an older goal
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            racer.reached_goal = True
            if racer.place is None:
                self.get_logger().warn(f'{racer.name}: reached the goal without crossing the line?')
        elif status == GoalStatus.STATUS_ABORTED:
            self.handle_failure(racer, 'navigation aborted')
        # CANCELED: stopped by this node after the finish line

    def handle_failure(self, racer, reason):
        if self.state != RACING or racer.stopped or racer.dnf_reason:
            return
        # The winner also keeps its goal, so it drives on and leaves room behind the line
        if racer.place is not None and racer.reached_goal:
            return
        if racer.retries >= self.max_retries:
            racer.dnf_reason = reason
            self.get_logger().error(f'{racer.name}: {reason}, out of retries -> DNF.')
            return
        racer.retries += 1
        self.get_logger().warn(
            f'{racer.name}: {reason}, sending the goal again '
            f'({racer.retries}/{self.max_retries}).')
        self.send_goal(racer)

    def stop(self, racer):
        racer.stopped = True
        if racer.goal_handle is not None:
            racer.goal_handle.cancel_goal_async()

    # ------------------------------------------------------------------ race

    def step(self):
        if self.state == WAITING:
            self.wait_for_robots()
        elif self.state == COUNTDOWN:
            self.count_down()
        elif self.state == RACING:
            self.watch_race()
        elif self.seconds_since(self.state_since) > 2.0:
            # DONE: keep spinning a moment so the last stop request goes out
            self.done = True

    def wait_for_robots(self):
        missing = [r.name for r in self.racers
                   if not r.client.server_is_ready() or self.robot_position(r.name) is None]
        if missing:
            if self.seconds_since(self.state_since) > 5.0:
                self.get_logger().info(f'Still waiting for {missing}...')
                self.state_since = self.get_clock().now()
            return

        for racer in self.racers:
            if self.random_speed:
                racer.speed_percent = round(random.uniform(self.speed_min, self.speed_max), 1)
            self.get_logger().info(f'{racer.name}: top speed {racer.speed_percent:.1f} %')
        self.publish_speed_limits()

        self.state = COUNTDOWN
        self.state_since = self.get_clock().now()

    def count_down(self):
        remaining = self.countdown - self.seconds_since(self.state_since)
        count = math.ceil(remaining)
        if remaining > 0.0:
            if count != self.last_count:
                self.get_logger().info(f'{count}...')
                self.last_count = count
            return

        order = list(self.racers)
        random.shuffle(order)
        for index, racer in enumerate(order):
            racer.release_delay = index * self.start_interval
        self.get_logger().info('GO! Start order: ' + ', '.join(
            f'{racer.name} (+{racer.release_delay:.1f} s)' for racer in order))
        self.start_time = self.get_clock().now()
        self.last_speed_publish = self.start_time
        self.state = RACING

    def watch_race(self):
        for racer in self.racers:
            if not racer.released and self.race_time() >= racer.release_delay:
                racer.released = True
                self.send_goal(racer)
        # The controller may have started after the first speed limit message
        if self.seconds_since(self.last_speed_publish) > 1.0:
            self.publish_speed_limits()
            self.last_speed_publish = self.get_clock().now()

        for racer in self.racers:
            if racer.place is not None or racer.dnf_reason:
                continue
            position = self.robot_position(racer.name)
            if position is None or not crossed_finish_line(*position, self.finish_line):
                continue

            racer.finish_time = self.race_time()
            racer.place = 1 + sum(1 for r in self.racers if r.place is not None)
            if racer.place == 1:
                self.get_logger().info(
                    f'*** {racer.name} WINS in {racer.finish_time:.1f} s ***')
            else:
                self.get_logger().info(
                    f'{racer.name} finishes {racer.place}. in {racer.finish_time:.1f} s, '
                    'stopping it behind the line.')
                self.stop(racer)

        if self.race_time() > self.race_timeout:
            for racer in self.racers:
                if racer.place is None and not racer.dnf_reason:
                    racer.dnf_reason = 'race timeout'
                    self.stop(racer)

        if all(r.place is not None or r.dnf_reason for r in self.racers):
            self.print_result()
            self.state = DONE
            self.state_since = self.get_clock().now()

    def print_result(self):
        winner_time = min((r.finish_time for r in self.racers if r.finish_time), default=None)
        lines = ['', '======== RACE RESULT ========']
        ranked = sorted(self.racers, key=lambda r: (r.place is None, r.place or 0))
        for racer in ranked:
            if racer.place is None:
                lines.append(f'  DNF  {racer.name:6s} ({racer.dnf_reason}), '
                             f'speed {racer.speed_percent:.1f} %')
                continue
            gap = '' if racer.place == 1 else f' (+{racer.finish_time - winner_time:.1f} s)'
            lines.append(f'  {racer.place}.   {racer.name:6s} {racer.finish_time:6.1f} s{gap}, '
                         f'speed {racer.speed_percent:.1f} %, retries {racer.retries}')
        lines.append('=============================')
        self.get_logger().info('\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = RaceManager()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=STEP_PERIOD)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # Ctrl+C already shuts rclpy down in Humble
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()