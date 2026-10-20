#!/usr/bin/env python3
"""
Proximity guard: sits between the Nav2 velocity smoother and the collision monitor.

cmd_vel_raw (Nav2) -> proximity_guard -> cmd_vel_guarded -> collision_monitor -> cmd_vel

Modes:
- NORMAL:       Nav2 commands pass through.
- FRONT_ESCAPE: driving forward with an obstacle closer than trigger_distance in front
                of the footprint -> stop, then back up escape_distance.
- REVERSE_OUT:  Nav2 keeps commanding motion but the robot neither moves nor rotates
                for stuck_time seconds, there is no room to rotate in place
                (e.g. a narrow corridor), and the global plan leads behind the robot
                -> reverse along the corridor until the robot can rotate, then hand
                control back to Nav2.

Reversing (by Nav2) with an obstacle closer than trigger_distance behind -> stop.
Rotations and curved motion are left to the collision monitor, which simulates the
full footprint and also protects the maneuvers of this node.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


NORMAL = 'NORMAL'
FRONT_ESCAPE = 'FRONT_ESCAPE'
REVERSE_OUT = 'REVERSE_OUT'


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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

        # Reverse-out: the robot does not move although Nav2 commands motion,
        # and there is no room to rotate in place
        self.stuck_time = self.declare_parameter('stuck_time', 3.0).value
        self.stuck_min_motion = self.declare_parameter('stuck_min_motion', 0.05).value
        self.stuck_min_rotation = self.declare_parameter('stuck_min_rotation', 0.10).value
        # Circle swept when rotating in place (circumscribed radius 1.08 m) plus a margin
        # for barriers that are wider at the base than at lidar height
        self.spin_radius = self.declare_parameter('spin_radius', 1.35).value
        # After the spin circle is clear, keep reversing this far so Nav2 can rotate
        # with a comfortable margin instead of crawling at the edge of the corridor
        self.reverse_extra_distance = self.declare_parameter('reverse_extra_distance', 0.6).value
        self.reverse_speed = self.declare_parameter('reverse_speed', 0.15).value
        self.reverse_max_distance = self.declare_parameter('reverse_max_distance', 5.0).value
        self.reverse_max_angular = self.declare_parameter('reverse_max_angular', 0.25).value
        self.reverse_heading_gain = self.declare_parameter('reverse_heading_gain', 1.0).value
        self.reverse_center_gain = self.declare_parameter('reverse_center_gain', 0.3).value
        # Side walls are looked for alongside the robot and this far behind it
        self.side_lookbehind = self.declare_parameter('side_lookbehind', 0.5).value
        # Side distances are capped so an open side does not dominate the steering
        self.side_cap = self.declare_parameter('side_cap', 1.0).value
        self.max_reverse_outs = self.declare_parameter('max_reverse_outs', 3).value
        self.reverse_window = self.declare_parameter('reverse_window', 60.0).value
        # Reverse-out is only used when the global plan leads behind the robot:
        # the plan point path_lookahead meters away must be more than
        # path_behind_angle radians (~115 deg) off the robot heading
        self.path_lookahead = self.declare_parameter('path_lookahead', 1.5).value
        self.path_behind_angle = self.declare_parameter('path_behind_angle', 2.0).value
        self.plan_timeout = self.declare_parameter('plan_timeout', 3.0).value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value

        # Sensor state
        self.front_clearance = math.inf
        self.rear_clearance = math.inf
        self.nearest_obstacle = math.inf
        self.side = {
            'front_left': self.side_cap, 'front_right': self.side_cap,
            'rear_left': self.side_cap, 'rear_right': self.side_cap,
        }
        self.last_scan_time = None
        self.pose = None  # (x, y, yaw) from odometry

        # Maneuver state
        self.mode = NORMAL
        self.maneuver_start = None
        self.maneuver_start_pose = None
        self.clear_pose = None      # pose where the spin circle first became clear
        self.escape_history = []
        self.reverse_history = []
        self.stuck_ref = None       # (time, pose) at the start of the current stuck window
        self.last_cmd_time = None

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(LaserScan, 'scan', self.scan_callback, sensor_qos)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        # Global plan from the Nav2 planner (map frame)
        self.plan = None
        self.plan_time = None
        self.create_subscription(Path, 'plan', self.plan_callback, 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Twist, 'cmd_vel_raw', self.cmd_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_guarded', 10)
        self.create_timer(0.05, self.maneuver_step)

        self.get_logger().info(
            f'Proximity guard started: front trigger {self.trigger_distance:.2f} m, '
            f'spin radius {self.spin_radius:.2f} m'
        )

    # ------------------------------------------------------------------ helpers

    def seconds_since(self, stamp):
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def recent(self, history, window):
        return [t for t in history if self.seconds_since(t) < window]

    def scan_is_fresh(self):
        return self.last_scan_time is not None and self.seconds_since(self.last_scan_time) < self.scan_timeout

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
        hl = self.half_length
        hw = self.half_width
        band = hw + self.side_margin
        front = math.inf
        rear = math.inf
        nearest = math.inf
        front_left = front_right = rear_left = rear_right = self.side_cap

        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                x = self.lidar_x + r * math.cos(angle)
                y = self.lidar_y + r * math.sin(angle)
                nearest = min(nearest, math.hypot(x, y))

                # Band the robot sweeps when driving straight forward / backward
                if abs(y) <= band:
                    if x > hl:
                        front = min(front, x - hl)
                    elif x < -hl:
                        rear = min(rear, -x - hl)

                # Walls beside the robot, used to steer while reversing out
                if abs(y) > hw:
                    lateral = abs(y) - hw
                    if 0.0 <= x <= hl:
                        if y > 0.0:
                            front_left = min(front_left, lateral)
                        else:
                            front_right = min(front_right, lateral)
                    elif -(hl + self.side_lookbehind) <= x < 0.0:
                        if y > 0.0:
                            rear_left = min(rear_left, lateral)
                        else:
                            rear_right = min(rear_right, lateral)
            angle += msg.angle_increment

        self.front_clearance = front
        self.rear_clearance = rear
        self.nearest_obstacle = nearest
        self.side = {
            'front_left': front_left, 'front_right': front_right,
            'rear_left': rear_left, 'rear_right': rear_right,
        }
        self.last_scan_time = self.get_clock().now()

    # ------------------------------------------------------------------ commands

    def cmd_callback(self, msg: Twist):
        if self.mode != NORMAL:
            return  # the maneuver timer owns the output

        if not self.scan_is_fresh():
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('No recent scan, holding the robot.', throttle_duration_sec=1.0)
            return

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

        self.cmd_pub.publish(msg)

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

        angle = self.path_angle()
        if angle is None or abs(angle) < self.path_behind_angle:
            self.get_logger().warn(
                'Robot is not moving, but the plan does not lead behind it; leaving it to Nav2.',
                throttle_duration_sec=2.0,
            )
            return False
        return True

    def start_reverse_out(self) -> bool:
        self.reverse_history = self.recent(self.reverse_history, self.reverse_window)
        if len(self.reverse_history) >= self.max_reverse_outs:
            self.get_logger().warn(
                'Stuck, but the reverse-out limit is reached; leaving it to Nav2 recovery.',
                throttle_duration_sec=2.0,
            )
            return False
        if self.rear_clearance < self.escape_min_clearance:
            self.get_logger().warn(
                f'Stuck, but the rear is blocked ({self.rear_clearance:.2f} m).',
                throttle_duration_sec=2.0,
            )
            return False

        now = self.get_clock().now()
        self.reverse_history.append(now)
        self.mode = REVERSE_OUT
        self.maneuver_start = now
        self.maneuver_start_pose = self.pose
        self.cmd_pub.publish(Twist())
        self.get_logger().warn(
            f'Stuck in a narrow space, reversing out '
            f'({len(self.reverse_history)}/{self.max_reverse_outs}).'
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

    def reverse_out_step(self):
        if self.seconds_since(self.maneuver_start) < self.settle_time:
            self.cmd_pub.publish(Twist())
            return
        if not self.scan_is_fresh():
            self.finish_maneuver('Reverse-out aborted, no recent scan.')
            return
        if self.rear_clearance < self.escape_min_clearance:
            self.finish_maneuver(
                f'Reverse-out stopped, rear clearance {self.rear_clearance:.2f} m.'
            )
            return
        traveled = math.hypot(
            self.pose[0] - self.maneuver_start_pose[0],
            self.pose[1] - self.maneuver_start_pose[1],
        )
        if traveled > self.reverse_max_distance:
            self.finish_maneuver(f'Reverse-out stopped after {traveled:.2f} m.')
            return

        # Once there is room to rotate, keep backing up straight for a margin
        if self.clear_pose is None and self.nearest_obstacle > self.spin_radius:
            self.clear_pose = self.pose
            self.get_logger().info('Room to rotate, backing up a little more for margin.')
        if self.clear_pose is not None:
            extra = math.hypot(
                self.pose[0] - self.clear_pose[0],
                self.pose[1] - self.clear_pose[1],
            )
            if extra >= self.reverse_extra_distance:
                self.finish_maneuver(
                    f'Reverse-out finished, {extra:.2f} m past the point with room to rotate.'
                )
                return
            twist = Twist()
            twist.linear.x = -self.reverse_speed
            self.cmd_pub.publish(twist)
            return

        # Positive error: that end of the robot is closer to the right wall
        rear_err = self.side['rear_left'] - self.side['rear_right']
        front_err = self.side['front_left'] - self.side['front_right']
        heading_term = 0.5 * (rear_err - front_err)   # robot angled relative to the corridor
        center_term = 0.5 * (rear_err + front_err)    # robot shifted toward one wall
        # While reversing, a negative angular velocity moves the rear toward +y (left)
        # and the front toward -y, so this aligns and centers the robot in the corridor
        omega = -(self.reverse_heading_gain * heading_term
                  + self.reverse_center_gain * center_term)
        omega = max(-self.reverse_max_angular, min(self.reverse_max_angular, omega))

        twist = Twist()
        twist.linear.x = -self.reverse_speed
        twist.angular.z = omega
        self.cmd_pub.publish(twist)

    def finish_maneuver(self, reason: str):
        self.mode = NORMAL
        self.clear_pose = None
        self.maneuver_start = None
        self.maneuver_start_pose = None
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