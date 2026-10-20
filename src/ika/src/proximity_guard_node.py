#!/usr/bin/env python3
"""
Proximity guard: sits between the Nav2 velocity smoother and the collision monitor.

cmd_vel_raw (Nav2) -> proximity_guard -> cmd_vel_guarded -> collision_monitor -> cmd_vel

Modes:
- NORMAL:       Nav2 commands pass through.
- FRONT_ESCAPE: driving forward with an obstacle closer than trigger_distance in front
                of the footprint -> stop, then back up escape_distance.
- REVERSE_OUT:  Nav2 keeps commanding motion but the robot neither moves nor rotates
                for stuck_time seconds and there is no room to rotate in place:
                * the global plan leads behind the robot (e.g. a narrow corridor)
                  -> back up along lidar-checked arcs until the robot can rotate;
                * otherwise (e.g. blocked in the middle of a turn)
                  -> back up unstick_distance along the same arcs to make room.
                Then control goes back to Nav2.

Reversing (by Nav2) with an obstacle closer than trigger_distance behind -> stop.
Driving forward while turning -> the turn rate is limited so the rear corner does not
swing into an obstacle beside the rear of the robot.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


NORMAL = 'NORMAL'
FRONT_ESCAPE = 'FRONT_ESCAPE'
REVERSE_OUT = 'REVERSE_OUT'

# Kinds of backward maneuver driven in REVERSE_OUT mode
LEAVE_CORRIDOR = 'leave_corridor'  # plan leads behind: back up until the robot can rotate
UNSTICK = 'unstick'                # blocked while turning: back up a little to make room

CONTROL_PERIOD = 0.05  # [s] period of the maneuver timer

# Candidate backward arcs, as fractions of reverse_max_curvature
CURVATURE_FRACTIONS = [-1.0, -0.75, -0.5, -0.33, -0.17, -0.08, 0.0,
                       0.08, 0.17, 0.33, 0.5, 0.75, 1.0]


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rectangle_distance(px, py, half_length, half_width):
    """Distance from points, given in the rectangle frame, to the rectangle (0 inside)."""
    return np.hypot(np.maximum(np.abs(px) - half_length, 0.0),
                    np.maximum(np.abs(py) - half_width, 0.0))


class ProximityGuard(Node):

    def __init__(self):
        super().__init__('proximity_guard')

        # Real footprint (no padding) relative to base_link: wheels reach x=±0.93, y=±0.55
        self.half_length = self.declare_parameter('half_length', 0.93).value
        self.half_width = self.declare_parameter('half_width', 0.55).value
        # Lidar position relative to base_link (mounted at the center, no yaw)
        self.lidar_x = self.declare_parameter('lidar_x', 0.0).value
        self.lidar_y = self.declare_parameter('lidar_y', 0.0).value
        self.scan_timeout = self.declare_parameter('scan_timeout', 0.5).value
        # Only points this close to the robot are used to plan the reverse maneuver
        self.eval_radius = self.declare_parameter('eval_radius', 3.5).value

        # Front escape: obstacle straight ahead closer than trigger_distance.
        # The lidar sees barriers at 0.65 m height where they are narrower than at the base.
        self.side_margin = self.declare_parameter('side_margin', 0.05).value
        self.trigger_distance = self.declare_parameter('trigger_distance', 0.30).value
        self.escape_speed = self.declare_parameter('escape_speed', 0.15).value
        self.escape_distance = self.declare_parameter('escape_distance', 0.40).value
        self.escape_min_clearance = self.declare_parameter('escape_min_clearance', 0.20).value
        self.settle_time = self.declare_parameter('settle_time', 0.3).value
        self.max_escapes = self.declare_parameter('max_escapes', 3).value
        self.escape_window = self.declare_parameter('escape_window', 20.0).value

        # Reverse-out trigger: the robot does not move although Nav2 commands motion,
        # there is no room to rotate in place and the global plan leads behind the robot
        self.stuck_time = self.declare_parameter('stuck_time', 3.0).value
        self.stuck_min_motion = self.declare_parameter('stuck_min_motion', 0.05).value
        self.stuck_min_rotation = self.declare_parameter('stuck_min_rotation', 0.10).value
        # Circle swept when rotating in place (circumscribed radius 1.08 m) plus a margin
        # for barriers that are wider at the base than at lidar height
        # Must stay above the padded circumscribed radius used by Nav2 (~1.36 m with
        # 0.20 m padding), otherwise the rotation shim refuses to rotate where this node
        # thinks there is room
        self.spin_radius = self.declare_parameter('spin_radius', 1.45).value
        # After the spin circle is clear, keep reversing this far so Nav2 can rotate
        # with a comfortable margin
        self.reverse_extra_distance = self.declare_parameter('reverse_extra_distance', 0.6).value
        # After a reverse-out only rotation is allowed for this long, so Nav2 turns in
        # place toward the path instead of driving forward in an arc next to the walls
        self.rotate_first_time = self.declare_parameter('rotate_first_time', 1.5).value
        self.max_reverse_outs = self.declare_parameter('max_reverse_outs', 3).value
        self.reverse_window = self.declare_parameter('reverse_window', 60.0).value
        # Unstick: blocked while turning with the plan not behind the robot -> back up
        # this far along the safest arc so Nav2 has room to turn, at most max_unsticks
        # times per unstick_window seconds
        self.unstick_distance = self.declare_parameter('unstick_distance', 0.6).value
        self.max_unsticks = self.declare_parameter('max_unsticks', 3).value
        self.unstick_window = self.declare_parameter('unstick_window', 30.0).value
        # The plan point path_lookahead meters away must be more than path_behind_angle
        # radians (~115 deg) off the robot heading
        self.path_lookahead = self.declare_parameter('path_lookahead', 1.5).value
        self.path_behind_angle = self.declare_parameter('path_behind_angle', 2.0).value
        self.plan_timeout = self.declare_parameter('plan_timeout', 3.0).value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value

        # Reverse-out motion: every cycle several backward arcs are checked against the
        # lidar with the real footprint; the safe arc that ends with the most room to
        # rotate is driven, preferring straight arcs and the arc driven last cycle
        self.reverse_max_speed = self.declare_parameter('reverse_max_speed', 0.35).value
        self.reverse_min_speed = self.declare_parameter('reverse_min_speed', 0.10).value
        self.reverse_accel = self.declare_parameter('reverse_accel', 0.5).value
        # Speed rises from min to max while the arc clearance goes from the safety
        # margin to safety margin + slow band
        self.reverse_slow_band = self.declare_parameter('reverse_slow_band', 0.3).value
        # Barrier bases are ~0.2 m wider than what the lidar sees at 0.65 m height
        self.reverse_safety_margin = self.declare_parameter('reverse_safety_margin', 0.20).value
        # Tightest backward arc: 0.6 1/m = 1.67 m radius
        self.reverse_max_curvature = self.declare_parameter('reverse_max_curvature', 0.6).value
        self.reverse_horizon = self.declare_parameter('reverse_horizon', 1.2).value
        self.reverse_step = self.declare_parameter('reverse_step', 0.15).value
        self.reverse_turn_weight = self.declare_parameter('reverse_turn_weight', 0.1).value
        self.reverse_change_weight = self.declare_parameter('reverse_change_weight', 0.2).value
        self.reverse_max_distance = self.declare_parameter('reverse_max_distance', 15.0).value

        # Rear swing limit: turning while driving forward swings the rear corner outward.
        # This margin is kept between the swinging corner and the measured obstacle.
        self.rear_swing_limit = self.declare_parameter('rear_swing_limit', True).value
        self.rear_swing_margin = self.declare_parameter('rear_swing_margin', 0.22).value
        # Side walls are looked for alongside the robot and this far behind it
        self.side_lookbehind = self.declare_parameter('side_lookbehind', 0.5).value
        # Side distances are capped so an open side counts as "far"
        self.side_cap = self.declare_parameter('side_cap', 1.0).value

        self.curvatures = self.reverse_max_curvature * np.array(CURVATURE_FRACTIONS)
        self.arc_lengths = np.arange(
            self.reverse_step, self.reverse_horizon + 1e-6, self.reverse_step)

        # Sensor state
        self.front_clearance = math.inf
        self.rear_clearance = math.inf
        self.nearest_obstacle = math.inf
        self.side = {
            'front_left': self.side_cap, 'front_right': self.side_cap,
            'rear_left': self.side_cap, 'rear_right': self.side_cap,
        }
        self.points = np.empty((0, 2))  # nearby lidar points in the robot frame
        self.last_scan_time = None
        self.pose = None  # (x, y, yaw) from odometry

        # Maneuver state
        self.mode = NORMAL
        self.maneuver_start = None
        self.maneuver_start_pose = None
        self.clear_pose = None      # pose where the spin circle first became clear
        self.reverse_cmd_speed = 0.0
        self.reverse_curvature = 0.0
        self.rotate_only_until = None  # end of the rotation-only window after a reverse-out
        self.stuck_kind = LEAVE_CORRIDOR  # set by robot_is_stuck
        self.maneuver_kind = LEAVE_CORRIDOR
        self.maneuver_max_distance = self.reverse_max_distance
        self.unstick_history = []
        self.escape_history = []
        self.reverse_history = []
        self.stuck_ref = None       # (time, pose) at the start of the current stuck window
        self.last_cmd_time = None

        # Global plan from the Nav2 planner (map frame)
        self.plan = None
        self.plan_time = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(LaserScan, 'scan', self.scan_callback, sensor_qos)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(Path, 'plan', self.plan_callback, 1)
        self.create_subscription(Twist, 'cmd_vel_raw', self.cmd_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_guarded', 10)
        self.create_timer(CONTROL_PERIOD, self.maneuver_step)

        self.get_logger().info(
            f'Proximity guard started: front trigger {self.trigger_distance:.2f} m, '
            f'spin radius {self.spin_radius:.2f} m, '
            f'reverse speed up to {self.reverse_max_speed:.2f} m/s'
        )

    # ------------------------------------------------------------------ helpers

    def seconds_since(self, stamp):
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def recent(self, history, window):
        return [t for t in history if self.seconds_since(t) < window]

    def scan_is_fresh(self):
        return self.last_scan_time is not None and self.seconds_since(self.last_scan_time) < self.scan_timeout

    def distance_from(self, pose):
        return math.hypot(self.pose[0] - pose[0], self.pose[1] - pose[1])

    def side_min(self, lateral, mask):
        if not mask.any():
            return self.side_cap
        return float(min(self.side_cap, np.min(lateral[mask])))

    # ------------------------------------------------------------------ sensing

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quaternion(msg.pose.pose.orientation))

    def plan_callback(self, msg: Path):
        self.plan = msg
        self.plan_time = self.get_clock().now()

    def path_angle(self):
        """Angle of the global plan relative to the robot heading, or None if unknown."""
        if self.plan is None or not self.plan.poses:
            return None
        if self.seconds_since(self.plan_time) > self.plan_timeout:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.plan.header.frame_id, self.robot_frame, Time())
        except TransformException as ex:
            self.get_logger().warn(f'No transform for the plan: {ex}', throttle_duration_sec=2.0)
            return None

        rx = tf.transform.translation.x
        ry = tf.transform.translation.y
        ryaw = yaw_from_quaternion(tf.transform.rotation)

        # First plan point at least path_lookahead away from the robot (or the goal)
        target = self.plan.poses[-1].pose.position
        for stamped in self.plan.poses:
            p = stamped.pose.position
            if math.hypot(p.x - rx, p.y - ry) >= self.path_lookahead:
                target = p
                break
        return angle_diff(math.atan2(target.y - ry, target.x - rx), ryaw)

    def scan_callback(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        x = self.lidar_x + ranges[valid] * np.cos(angles[valid])
        y = self.lidar_y + ranges[valid] * np.sin(angles[valid])
        distance = np.hypot(x, y)

        hl = self.half_length
        hw = self.half_width

        # Band the robot sweeps when driving straight forward / backward
        in_band = np.abs(y) <= hw + self.side_margin
        ahead = in_band & (x > hl)
        behind = in_band & (x < -hl)
        self.front_clearance = float(np.min(x[ahead] - hl)) if ahead.any() else math.inf
        self.rear_clearance = float(np.min(-x[behind] - hl)) if behind.any() else math.inf
        self.nearest_obstacle = float(np.min(distance)) if distance.size else math.inf

        # Walls beside the robot (front half and rear half, left and right)
        lateral = np.abs(y) - hw
        beside = lateral > 0.0
        front_half = beside & (x >= 0.0) & (x <= hl)
        rear_half = beside & (x < 0.0) & (x >= -(hl + self.side_lookbehind))
        self.side = {
            'front_left': self.side_min(lateral, front_half & (y > 0.0)),
            'front_right': self.side_min(lateral, front_half & (y < 0.0)),
            'rear_left': self.side_min(lateral, rear_half & (y > 0.0)),
            'rear_right': self.side_min(lateral, rear_half & (y < 0.0)),
        }

        # Nearby points, used to plan the reverse maneuver
        near = distance <= self.eval_radius
        self.points = np.column_stack((x[near], y[near]))
        self.last_scan_time = self.get_clock().now()

    # ------------------------------------------------------------------ commands

    def cmd_callback(self, msg: Twist):
        if self.mode != NORMAL:
            return  # the maneuver timer owns the output

        if not self.scan_is_fresh():
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('No recent scan, holding the robot.', throttle_duration_sec=1.0)
            return

        # Right after a reverse-out, only allow rotation so Nav2 turns in place toward
        # the path instead of driving forward in an arc next to the walls
        if self.rotate_only_until is not None:
            if self.get_clock().now() < self.rotate_only_until:
                rotate = Twist()
                rotate.angular.z = msg.angular.z
                self.cmd_pub.publish(rotate)
                return
            self.rotate_only_until = None

        if self.robot_is_stuck(msg) and self.start_reverse_out():
            return

        if msg.linear.x > 0.01 and self.front_clearance < self.trigger_distance:
            self.handle_front_obstacle()
            return

        if msg.linear.x < -0.01 and self.rear_clearance < self.trigger_distance:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(
                f'Obstacle {self.rear_clearance:.2f} m behind, stopping.',
                throttle_duration_sec=0.5,
            )
            return

        self.cmd_pub.publish(self.limit_rear_swing(msg))

    def limit_rear_swing(self, msg: Twist) -> Twist:
        """Limit the turn rate so the rear corner does not swing into a nearby obstacle.

        While driving forward, turning left swings the rear-right corner to the right and
        turning right swings the rear-left corner to the left. For a turn radius R the
        corner sweeps outward by about half_length^2 / (2 * (R + half_width)), so R is
        kept large enough for that sweep to fit into the measured side clearance.
        """
        if not self.rear_swing_limit or msg.linear.x < 0.05 or abs(msg.angular.z) < 1e-3:
            return msg

        # Clearance on the side the rear corner swings toward
        clearance = self.side['rear_right'] if msg.angular.z > 0.0 else self.side['rear_left']
        room = clearance - self.rear_swing_margin

        if room <= 0.0:
            max_omega = 0.0
        else:
            min_radius = self.half_length ** 2 / (2.0 * room) - self.half_width
            if min_radius <= 0.0:
                return msg
            max_omega = msg.linear.x / min_radius

        if abs(msg.angular.z) <= max_omega:
            return msg

        limited = Twist()
        limited.linear.x = msg.linear.x
        limited.angular.z = math.copysign(max_omega, msg.angular.z)
        self.get_logger().info(
            f'Rear is {clearance:.2f} m from an obstacle, limiting turn rate '
            f'{msg.angular.z:.2f} -> {limited.angular.z:.2f} rad/s.',
            throttle_duration_sec=1.0,
        )
        return limited

    def robot_is_stuck(self, msg: Twist) -> bool:
        now = self.get_clock().now()
        commanding = abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.05

        # Nav2 went quiet (goal reached, canceled or aborted): start over
        if self.last_cmd_time is not None and self.seconds_since(self.last_cmd_time) > 1.0:
            self.stuck_ref = None
        self.last_cmd_time = now

        if self.pose is None:
            return False
        if self.stuck_ref is None:
            if commanding:
                self.stuck_ref = (now, self.pose)
            return False

        ref_time, ref_pose = self.stuck_ref
        if self.seconds_since(ref_time) < self.stuck_time:
            return False

        moved = math.hypot(self.pose[0] - ref_pose[0], self.pose[1] - ref_pose[1])
        rotated = abs(angle_diff(self.pose[2], ref_pose[2]))
        # Start a new observation window either way
        self.stuck_ref = (now, self.pose) if commanding else None
        if moved >= self.stuck_min_motion or rotated >= self.stuck_min_rotation:
            return False

        if self.nearest_obstacle > self.spin_radius:
            self.get_logger().warn(
                'Robot is not moving but has room to rotate, leaving it to Nav2.',
                throttle_duration_sec=2.0,
            )
            return False

        # Plan behind the robot: leave the corridor backwards. Otherwise the robot is
        # blocked in the middle of a turn: back up a little to make room.
        angle = self.path_angle()
        if angle is not None and abs(angle) >= self.path_behind_angle:
            self.stuck_kind = LEAVE_CORRIDOR
        else:
            self.stuck_kind = UNSTICK
        return True

    def start_reverse_out(self) -> bool:
        unstick = self.stuck_kind == UNSTICK
        if unstick:
            self.unstick_history = self.recent(self.unstick_history, self.unstick_window)
            history, limit = self.unstick_history, self.max_unsticks
        else:
            self.reverse_history = self.recent(self.reverse_history, self.reverse_window)
            history, limit = self.reverse_history, self.max_reverse_outs
        if len(history) >= limit:
            self.get_logger().warn(
                f'Stuck, but the {self.stuck_kind} limit is reached; leaving it to Nav2 recovery.',
                throttle_duration_sec=2.0,
            )
            return False

        self.reverse_curvature = 0.0
        if self.plan_reverse_arc() is None:
            self.get_logger().warn(
                'Stuck, but there is no safe way to back up.',
                throttle_duration_sec=2.0,
            )
            return False

        now = self.get_clock().now()
        history.append(now)
        self.mode = REVERSE_OUT
        self.maneuver_kind = self.stuck_kind
        self.maneuver_max_distance = self.unstick_distance if unstick else self.reverse_max_distance
        self.maneuver_start = now
        self.maneuver_start_pose = self.pose
        self.clear_pose = None
        self.reverse_cmd_speed = 0.0
        self.cmd_pub.publish(Twist())
        if unstick:
            self.get_logger().warn(
                f'Blocked while turning, backing up {self.unstick_distance:.2f} m to make room '
                f'({len(history)}/{limit}).'
            )
        else:
            self.get_logger().warn(
                f'Stuck in a narrow space, reversing out ({len(history)}/{limit}).'
            )
        return True

    def handle_front_obstacle(self):
        self.escape_history = self.recent(self.escape_history, self.escape_window)
        can_escape = (
            len(self.escape_history) < self.max_escapes
            and self.rear_clearance > self.escape_min_clearance
        )

        self.cmd_pub.publish(Twist())
        if can_escape:
            now = self.get_clock().now()
            self.escape_history.append(now)
            self.mode = FRONT_ESCAPE
            self.maneuver_start = now
            self.get_logger().warn(
                f'Obstacle {self.front_clearance:.2f} m ahead, backing up '
                f'({len(self.escape_history)}/{self.max_escapes}).'
            )
        else:
            self.get_logger().warn(
                f'Obstacle {self.front_clearance:.2f} m ahead, stopping '
                f'(rear {self.rear_clearance:.2f} m, escapes {len(self.escape_history)}).',
                throttle_duration_sec=0.5,
            )

    # ------------------------------------------------------------------ maneuvers

    def maneuver_step(self):
        if self.mode == FRONT_ESCAPE:
            self.front_escape_step()
        elif self.mode == REVERSE_OUT:
            self.reverse_out_step()

    def front_escape_step(self):
        elapsed = self.seconds_since(self.maneuver_start)

        # Let the robot come to rest before reversing
        if elapsed < self.settle_time:
            self.cmd_pub.publish(Twist())
            return
        if elapsed > self.settle_time + self.escape_distance / self.escape_speed:
            self.finish_maneuver('Front escape finished.')
            return
        if self.rear_clearance < self.escape_min_clearance or not self.scan_is_fresh():
            self.finish_maneuver(
                f'Front escape aborted, rear clearance {self.rear_clearance:.2f} m.'
            )
            return

        twist = Twist()
        twist.linear.x = -self.escape_speed
        self.cmd_pub.publish(twist)

    def plan_reverse_arc(self):
        """Choose the backward arc to drive, or None if no arc is safe.

        Each candidate arc is simulated for reverse_horizon meters with the real
        footprint. An arc is unsafe if it brings any lidar point closer than
        reverse_safety_margin to the footprint (and closer than it is now). Among the
        safe arcs, the one whose end pose has the most room to rotate wins; straight
        arcs and the arc driven last cycle are slightly preferred.
        Returns (curvature, clearance along the arc).
        """
        pts = self.points
        if pts.shape[0] == 0:
            return 0.0, math.inf

        k = self.curvatures[:, None]            # (K, 1)
        s = self.arc_lengths[None, :]           # (1, M) distance backed up
        th = k * s                              # heading change along the arc
        straight = np.abs(k) < 1e-6
        safe_k = np.where(straight, 1.0, k)
        # Pose after backing up s meters with curvature k (robot frame, x forward)
        xs = np.where(straight, -s, -np.sin(th) / safe_k)
        ys = np.where(straight, 0.0, (np.cos(th) - 1.0) / safe_k)

        # Distance of every point to the footprint at every pose: (K, M, N)
        dx = pts[None, None, :, 0] - xs[:, :, None]
        dy = pts[None, None, :, 1] - ys[:, :, None]
        cos_t = np.cos(th)[:, :, None]
        sin_t = np.sin(th)[:, :, None]
        dist = rectangle_distance(cos_t * dx + sin_t * dy, -sin_t * dx + cos_t * dy,
                                  self.half_length, self.half_width)
        closest = dist.min(axis=1)              # (K, N) closest approach of each point
        now = rectangle_distance(pts[:, 0], pts[:, 1], self.half_length, self.half_width)

        # Points already inside the margin may stay there, but must not get closer
        unsafe = (closest < self.reverse_safety_margin) & (closest < now[None, :] - 0.01)
        safe = ~unsafe.any(axis=1)
        if not safe.any():
            return None

        clearance = closest.min(axis=1)
        end_room = np.hypot(pts[None, :, 0] - xs[:, -1:],
                            pts[None, :, 1] - ys[:, -1:]).min(axis=1)
        score = (end_room
                 + 0.5 * np.minimum(clearance, 0.6)
                 - self.reverse_turn_weight * np.abs(self.curvatures)
                 - self.reverse_change_weight * np.abs(self.curvatures - self.reverse_curvature))
        best = int(np.argmax(np.where(safe, score, -np.inf)))
        return float(self.curvatures[best]), float(clearance[best])

    def reverse_out_step(self):
        if self.seconds_since(self.maneuver_start) < self.settle_time:
            self.cmd_pub.publish(Twist())
            return
        if not self.scan_is_fresh():
            self.finish_maneuver('Reverse-out aborted, no recent scan.')
            return

        traveled = self.distance_from(self.maneuver_start_pose)
        if traveled > self.maneuver_max_distance:
            if self.maneuver_kind == UNSTICK:
                self.finish_maneuver(f'Backed up {traveled:.2f} m to make room, back to Nav2.')
            else:
                self.finish_maneuver(f'Reverse-out stopped after {traveled:.2f} m.')
            return

        # Once there is room to rotate: an unstick is done; leaving the corridor keeps
        # backing up a little more for margin
        if self.clear_pose is None and self.nearest_obstacle > self.spin_radius:
            if self.maneuver_kind == UNSTICK:
                self.finish_maneuver(f'Backed up {traveled:.2f} m, room to rotate, back to Nav2.')
                return
            self.clear_pose = self.pose
            self.get_logger().info('Room to rotate, backing up a little more for margin.')
        if (self.clear_pose is not None
                and self.distance_from(self.clear_pose) >= self.reverse_extra_distance):
            self.finish_maneuver(f'Reverse-out finished after {traveled:.2f} m, room to rotate.')
            self.rotate_only_until = self.get_clock().now() + Duration(seconds=self.rotate_first_time)
            return

        arc = self.plan_reverse_arc()
        if arc is None:
            self.finish_maneuver('Reverse-out stopped, no safe way to keep backing up.')
            return
        curvature, clearance = arc

        # Faster with more room around the chosen arc; accelerate smoothly
        ratio = min(max((clearance - self.reverse_safety_margin) / self.reverse_slow_band, 0.0), 1.0)
        target = self.reverse_min_speed + ratio * (self.reverse_max_speed - self.reverse_min_speed)
        speed = min(target, self.reverse_cmd_speed + self.reverse_accel * CONTROL_PERIOD)
        self.reverse_cmd_speed = speed
        self.reverse_curvature = curvature

        twist = Twist()
        twist.linear.x = -speed
        # Angular velocity = curvature * speed follows exactly the checked arc
        twist.angular.z = curvature * speed
        self.cmd_pub.publish(twist)
        self.get_logger().info(
            f'Reversing at {speed:.2f} m/s, curvature {curvature:+.2f}, '
            f'clearance {clearance:.2f} m, traveled {traveled:.2f} m.',
            throttle_duration_sec=2.0,
        )

    def finish_maneuver(self, reason: str):
        self.mode = NORMAL
        self.maneuver_start = None
        self.maneuver_start_pose = None
        self.clear_pose = None
        self.reverse_cmd_speed = 0.0
        self.reverse_curvature = 0.0
        self.stuck_ref = None
        self.cmd_pub.publish(Twist())
        self.get_logger().info(reason)


def main(args=None):
    rclpy.init(args=args)
    node = ProximityGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()