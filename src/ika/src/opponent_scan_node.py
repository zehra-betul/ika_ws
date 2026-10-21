#!/usr/bin/env python3
"""
Opponent scan: adds the other race robots to this robot's lidar scan.

The lidar (0.65 m above the ground) is mounted higher than the chassis of the other
robots (top at 0.625 m), so it only sees their 10 cm lidar puck. This node takes the
opponents' poses from TF (their AMCL + EKF publish map -> <opponent>/base_footprint),
intersects every lidar beam with each opponent's footprint rectangle and shortens the
beam where it hits one:

    scan (raw lidar) -> opponent_scan -> scan_with_opponents (local costmap, safety layers)

The result is an ordinary scan, so the costmaps mark and also clear the opponents
correctly while they move.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def footprint_hits(cx, cy, yaw, half_length, half_width, dir_x, dir_y):
    """Distance along every beam from the origin to a rectangle, inf where a beam misses.

    The rectangle is centered at (cx, cy) with heading yaw, all in the beam frame.
    dir_x, dir_y are the unit directions of the beams.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    # Beam origin and directions in the rectangle frame
    ox = -(c * cx + s * cy)
    oy = -(-s * cx + c * cy)
    bx = c * dir_x + s * dir_y
    by = -s * dir_x + c * dir_y

    # Slab method: the beam is inside the rectangle between t_near and t_far
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1 = (-half_length - ox) / bx
        tx2 = (half_length - ox) / bx
        ty1 = (-half_width - oy) / by
        ty2 = (half_width - oy) / by
    t_near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    t_far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    hit = (t_near <= t_far) & (t_far > 0.0)
    return np.where(hit, np.maximum(t_near, 0.0), np.inf)


class OpponentScan(Node):

    def __init__(self):
        super().__init__('opponent_scan')

        self.robot_name = self.declare_parameter('robot_name', 'ika1').value
        self.declare_parameter('race_robots', Parameter.Type.STRING_ARRAY)
        race_robots = self.get_parameter('race_robots').value or []
        self.opponents = [name for name in race_robots if name and name != self.robot_name]

        # Real footprint of the opponents (wheels reach x=±0.93, y=±0.55) plus a margin
        # for the pose error of their localization
        self.half_length = self.declare_parameter('half_length', 0.93).value
        self.half_width = self.declare_parameter('half_width', 0.55).value
        self.margin = self.declare_parameter('margin', 0.05).value
        # An opponent pose older than this is still used, but reported
        self.max_pose_age = self.declare_parameter('max_pose_age', 1.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)
        # Reliable, so best effort and reliable subscribers (costmaps, RViz) both receive it
        self.scan_pub = self.create_publisher(
            LaserScan, 'scan_with_opponents', QoSProfile(depth=5))

        self.get_logger().info(
            f'Opponent scan of {self.robot_name} started, opponents: {self.opponents}')

    def scan_callback(self, scan: LaserScan):
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        dir_x = np.cos(angles)
        dir_y = np.sin(angles)

        for opponent in self.opponents:
            try:
                # Latest available pose of the opponent in the frame of this lidar
                tf = self.tf_buffer.lookup_transform(
                    scan.header.frame_id, f'{opponent}/base_footprint', Time())
            except TransformException as ex:
                self.get_logger().warn(
                    f'No pose of {opponent}, it is missing from the scan: {ex}',
                    throttle_duration_sec=2.0)
                continue

            age = (Time.from_msg(scan.header.stamp) - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if age > self.max_pose_age:
                self.get_logger().warn(
                    f'Pose of {opponent} is {age:.1f} s old.', throttle_duration_sec=2.0)

            t = tf.transform
            hits = footprint_hits(
                t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation),
                self.half_length + self.margin, self.half_width + self.margin,
                dir_x, dir_y)
            # Hits out of the lidar range are not reported, like a real lidar
            hits[hits > scan.range_max] = np.inf
            hits = np.maximum(hits, scan.range_min)
            # fmin also replaces NaN readings by the opponent distance
            ranges = np.fmin(ranges, hits)

        out = LaserScan()
        out.header = scan.header
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.time_increment = scan.time_increment
        out.scan_time = scan.scan_time
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        out.ranges = ranges.tolist()
        out.intensities = scan.intensities
        self.scan_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OpponentScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()