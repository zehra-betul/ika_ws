#!/usr/bin/env python3
"""
Race manager: starts the race, lets faster robots overtake, watches the finish line and
announces the result.

1. Waits until every robot is localized and its Nav2 is ready.
2. Gives every robot a random top speed (Nav2 speed limit, in percent of max_speed).
3. Counts down and sends the robots their goal one after another, start_interval
   seconds apart in a random order, so they do not block each other at the start.
4. Follows the robots with TF (map -> <robot>/base_footprint) and projects them onto
   the track centerline of race.yaml, so it knows who is ahead and by how much.
5. Overtaking: when the follower is faster and close behind the leader in an overtaking
   zone of race.yaml, the leader keeps the lane it is in and the follower is sent
   through the other lane. Where the lanes join again, the robot behind slows down for
   a moment, so both do not squeeze into the corridor side by side.
6. A robot has finished when its center crosses the finish line. The winner keeps
   driving to the goal; every other robot is stopped right after the line.
7. A robot whose navigation gives up on the way gets its goal again, up to
   max_retries times. At the end the result is printed and the node exits.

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
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


WAITING = 'WAITING'
COUNTDOWN = 'COUNTDOWN'
RACING = 'RACING'
DONE = 'DONE'

STEP_PERIOD = 0.1        # [s]
STANDINGS_PERIOD = 10.0  # [s]
LEAD_HYSTERESIS = 0.5    # [m] the new leader must be this far ahead


def crossed_finish_line(x, y, area):
    """True when a robot center (x, y) is inside the finish area of race.yaml."""
    return area['x_min'] <= x <= area['x_max'] and area['y_min'] <= y <= area['y_max']


def track_progress(x, y, centerline):
    """Distance along the centerline to the point closest to (x, y)."""
    best_distance = math.inf
    best_progress = 0.0
    start = 0.0
    for (ax, ay), (bx, by) in zip(centerline, centerline[1:]):
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (length * length)))
        distance = math.hypot(x - (ax + t * dx), y - (ay + t * dy))
        if distance < best_distance:
            best_distance = distance
            best_progress = start + t * length
        start += length
    return best_progress


def distance_to_polyline(x, y, points):
    best = math.inf
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best


class Racer:
    """State of one robot during the race."""

    def __init__(self, name, client):
        self.name = name
        self.client = client
        self.goal_id = 0          # increases with every goal; older results are ignored
        self.goal_handle = None
        self.speed_percent = 100.0
        self.sent_limit = None
        self.release_delay = 0.0  # seconds after GO when this robot gets its goal
        self.released = False
        self.position = None
        self.progress = 0.0
        self.finish_time = None   # seconds after GO
        self.place = None
        self.sign_seen = False    # the camera sees a stop sign right now
        self.sign_distance = math.inf  # [m] from the camera
        self.reached_goal = False
        self.stopped = False      # stopped at the finish (not the winner)
        self.retries = 0
        self.dnf_reason = None

    @property
    def racing(self):
        return self.released and self.place is None and self.dnf_reason is None


class OvertakingZone:

    def __init__(self, config, centerline):
        self.name = config['name']
        self.lanes = [[tuple(point) for point in lane] for lane in config['lanes']]
        lane_progress = [track_progress(x, y, centerline) for lane in self.lanes
                         for x, y in lane]
        self.start = min(lane_progress)
        self.end = max(lane_progress)
        self.used = False


class RaceManager(Node):

    def __init__(self):
        super().__init__('race_manager')

        default_config = os.path.join(
            get_package_share_directory('ika'), 'config', 'race.yaml')
        race_config = self.declare_parameter('race_config', default_config).value
        self.countdown = self.declare_parameter('countdown', 3.0).value
        # Side by side, both robots head for the same lane at once and block each other.
        # They are released one after another in a random order, this many seconds apart.
        self.start_interval = self.declare_parameter('start_interval', 0.0).value
        self.random_speed = self.declare_parameter('random_speed', False).value
        self.speed_min = self.declare_parameter('speed_min_percent', 65.0).value
        self.speed_max = self.declare_parameter('speed_max_percent', 100.0).value
        # Overtaking: the follower must be at least this much faster [%] and at most
        # overtake_gap meters behind the leader
        self.min_speed_advantage = self.declare_parameter('min_speed_advantage', 5.0).value
        self.overtake_gap = self.declare_parameter('overtake_gap', 6.0).value
        # Where the lanes join, a robot less than merge_gap meters behind another one
        # drives at yield_percent until the gap is larger
        self.merge_gap = self.declare_parameter('merge_gap', 2.5).value
        self.yield_percent = self.declare_parameter('yield_percent', 50.0).value
        self.max_retries = self.declare_parameter('max_retries', 5).value
        self.race_timeout = self.declare_parameter('race_timeout', 600.0).value
        # A stop sign only counts on the last finish_zone meters of the track
        self.finish_zone = self.declare_parameter('finish_zone', 10.0).value
        # The winner drives closer to the sign to leave room for the next robot and stops
        # when its camera measures this distance [m]
        self.winner_stop_distance = self.declare_parameter('winner_stop_distance', 3.2).value

        with open(race_config) as f:
            race = yaml.safe_load(f)
        self.finish_line = race['finish']['line']
        self.finish_goal = race['finish']['goal']
        self.centerline = [tuple(point) for point in race.get('centerline', [])]
        self.zones = []
        if len(self.centerline) >= 2:
            self.zones = [OvertakingZone(zone, self.centerline)
                          for zone in race.get('overtaking_zones', [])]
        else:
            self.get_logger().warn('No centerline in the race config: no overtaking.')

        self.racers = []
        self.speed_pubs = {}
        for robot in race['robots']:
            name = robot['name']
            client = ActionClient(self, NavigateThroughPoses, f'/{name}/navigate_through_poses')
            self.racers.append(Racer(name, client))
            self.speed_pubs[name] = self.create_publisher(SpeedLimit, f'/{name}/speed_limit', 10)
            self.create_subscription(
                Bool, f'/{name}/stop_sign_detected',
                lambda msg, racer=self.racers[-1]: setattr(racer, 'sign_seen', msg.data), 10)
            self.create_subscription(
                Float32, f'/{name}/stop_sign_distance',
                lambda msg, racer=self.racers[-1]: setattr(racer, 'sign_distance', msg.data), 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = WAITING
        self.state_since = self.get_clock().now()
        self.start_time = None
        self.last_count = None
        self.last_speed_publish = None
        self.last_standings = 0.0
        self.leader = None
        self.done = False

        self.create_timer(STEP_PERIOD, self.step)
        zones = ', '.join(f'{z.name} ({z.start:.0f}-{z.end:.0f} m)' for z in self.zones)
        self.get_logger().info(
            f'Race manager ready, racers: {[r.name for r in self.racers]}, '
            f'overtaking zones: {zones or "none"}. Waiting for localization and Nav2...')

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

    def pose_msg(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def standings(self):
        """Robots still racing, the one furthest along the track first."""
        return sorted((r for r in self.racers if r.racing),
                      key=lambda r: r.progress, reverse=True)

    # ------------------------------------------------------------------ speed

    def target_limit(self, racer):
        """Top speed of a robot now: its race speed, lower while it gives way."""
        limit = racer.speed_percent
        ahead = [r for r in self.racers
                 if r is not racer and r.racing and r.progress > racer.progress]
        for zone in self.zones:
            in_merge = zone.end - 1.0 <= racer.progress <= zone.end + 6.0
            close_ahead = any(0.0 < r.progress - racer.progress < self.merge_gap for r in ahead)
            if in_merge and close_ahead:
                limit = min(limit, self.yield_percent)
        return limit

    def update_speed_limits(self, force=False):
        for racer in self.racers:
            limit = self.target_limit(racer) if racer.racing else racer.speed_percent
            if not force and limit == racer.sent_limit:
                continue
            if racer.sent_limit is not None and limit < racer.sent_limit:
                self.get_logger().info(f'{racer.name} gives way where the lanes join.')
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.percentage = True
            msg.speed_limit = limit
            self.speed_pubs[racer.name].publish(msg)
            racer.sent_limit = limit

    # ------------------------------------------------------------------ goals

    def send_goal(self, racer, points=()):
        """Send the robot through the given (x, y) points and then to the finish goal."""
        racer.goal_id += 1
        goal_id = racer.goal_id

        finish = (self.finish_goal['x'], self.finish_goal['y'])
        goal = NavigateThroughPoses.Goal()
        route = list(points) + [finish]
        for (x, y), (nx, ny) in zip(route, route[1:]):
            goal.poses.append(self.pose_msg(x, y, math.atan2(ny - y, nx - x)))
        goal.poses.append(self.pose_msg(finish[0], finish[1], self.finish_goal['yaw']))

        future = racer.client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.goal_response(racer, goal_id, f))

    def goal_response(self, racer, goal_id, future):
        if goal_id != racer.goal_id:
            return  # a newer goal was sent meanwhile
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.handle_failure(racer, 'goal rejected')
            return
        racer.goal_handle = goal_handle
        if racer.stopped:
            goal_handle.cancel_goal_async()
            return
        goal_handle.get_result_async().add_done_callback(
            lambda f: self.goal_result(racer, goal_id, f))

    def goal_result(self, racer, goal_id, future):
        if goal_id != racer.goal_id:
            return  # result of a replaced goal
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            racer.reached_goal = True
        elif status == GoalStatus.STATUS_ABORTED:
            self.handle_failure(racer, 'navigation aborted')
        # CANCELED: stopped by this node after the finish line

    def handle_failure(self, racer, reason):
        if self.state != RACING or racer.stopped or racer.dnf_reason or racer.reached_goal:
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
        self.update_speed_limits(force=True)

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

        for racer in self.racers:
            position = self.robot_position(racer.name)
            if position is not None:
                racer.position = position
                if self.centerline:
                    racer.progress = track_progress(*position, self.centerline)

        self.check_finish()
        self.stop_winner_at_sign()
        self.report_lead_changes()
        self.check_overtakes()

        force = self.seconds_since(self.last_speed_publish) > 1.0
        self.update_speed_limits(force=force)
        if force:
            self.last_speed_publish = self.get_clock().now()

        if self.race_time() > self.race_timeout:
            for racer in self.racers:
                if racer.place is None and not racer.dnf_reason:
                    racer.dnf_reason = 'race timeout'
                    self.stop(racer)

        # The winner is still driving after its finish, wait until it stands at the sign
        if all(r.dnf_reason or (r.place is not None and (r.stopped or r.reached_goal))
               for r in self.racers):
            self.print_result()
            self.state = DONE
            self.state_since = self.get_clock().now()

    def sees_finish(self, racer):
        """True when the camera sees the stop signs at the end of the track."""
        if not self.centerline:
            return racer.sign_seen
        track_length = sum(math.dist(a, b) for a, b in zip(self.centerline, self.centerline[1:]))
        return racer.sign_seen and racer.progress >= track_length - self.finish_zone

    def check_finish(self):
        for racer in self.racers:
            if not racer.racing or racer.position is None:
                continue
            # The camera decides; the finish area is only the backup for a missed sign
            if self.sees_finish(racer):
                self.get_logger().info(f'{racer.name} sees the stop sign.')
            elif crossed_finish_line(*racer.position, self.finish_line):
                self.get_logger().warn(
                    f'{racer.name} is in the finish area, but its camera missed the stop sign.')
            else:
                continue

            racer.finish_time = self.race_time()
            racer.place = 1 + sum(1 for r in self.racers if r.place is not None)
            if racer.place == 1:
                self.get_logger().info(
                    f'*** {racer.name} WINS in {racer.finish_time:.1f} s ***')
            else:
                self.get_logger().info(
                    f'{racer.name} finishes {racer.place}. in {racer.finish_time:.1f} s, '
                    'stopping it.')
                self.stop(racer)

    def stop_winner_at_sign(self):
        for racer in self.racers:
            if racer.place != 1 or racer.stopped or racer.reached_goal:
                continue
            if racer.sign_distance <= self.winner_stop_distance:
                self.get_logger().info(
                    f'{racer.name}: stop sign {racer.sign_distance:.1f} m ahead, stopping it.')
                self.stop(racer)

    def report_lead_changes(self):
        order = self.standings()
        if len(order) < 2 or not all(r.released for r in self.racers):
            return
        if self.leader is None:
            self.leader = order[0]
        elif order[0] is not self.leader and self.leader.racing:
            if order[0].progress > self.leader.progress + LEAD_HYSTERESIS:
                self.get_logger().info(f'>>> {order[0].name} takes the lead from '
                                       f'{self.leader.name}! <<<')
                self.leader = order[0]

        if self.race_time() - self.last_standings >= STANDINGS_PERIOD:
            self.last_standings = self.race_time()
            text = ', '.join(
                f'{i + 1}. {r.name} ({order[0].progress - r.progress:+.1f} m)' if i
                else f'1. {r.name} ({r.progress:.0f} m)' for i, r in enumerate(order))
            self.get_logger().info(f'[{self.race_time():.0f} s] {text}')

    def check_overtakes(self):
        order = self.standings()
        for leader, follower in zip(order, order[1:]):
            gap = leader.progress - follower.progress
            for zone in self.zones:
                if zone.used:
                    continue
                if not zone.start - 3.0 <= leader.progress <= zone.end - 8.0:
                    continue
                if gap > self.overtake_gap:
                    continue
                if follower.speed_percent - leader.speed_percent < self.min_speed_advantage:
                    continue
                self.start_overtake(zone, leader, follower)

    def start_overtake(self, zone, leader, follower):
        zone.used = True
        # The leader keeps the lane it is closest to, the follower takes the other one
        lanes = sorted(zone.lanes, key=lambda lane: distance_to_polyline(*leader.position, lane))
        leader_lane, follower_lane = lanes[0], lanes[1]

        def ahead_of(racer, lane):
            return [(x, y) for x, y in lane
                    if track_progress(x, y, self.centerline) > racer.progress + 1.0]

        self.send_goal(leader, ahead_of(leader, leader_lane))
        self.send_goal(follower, ahead_of(follower, follower_lane))
        self.get_logger().info(
            f'>>> {follower.name} ({follower.speed_percent:.0f} %) attacks {leader.name} '
            f'({leader.speed_percent:.0f} %) in the {zone.name}! <<<')

    def print_result(self):
        winner_time = min((r.finish_time for r in self.racers if r.finish_time is not None),
                          default=None)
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