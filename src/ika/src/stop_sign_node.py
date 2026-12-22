#!/usr/bin/env python3
"""
Stop sign detection with the front camera.

A stop sign is a red area that is about as wide as it is high and lies above the camera
level (the sign hangs at 1.2-1.8 m; red parts of other robots are lower). The distance
follows from its height in the image, the real height of the red area and the focal length
from camera_info, so no value has to be tuned for the camera.

    front_camera/image_raw, front_camera/camera_info -> stop_sign_detected (Bool)

stop_robot true  (single robot): the node stops the robot itself on cmd_vel.
stop_robot false (race): it only reports the sign, race_manager_node.py ends the race.
"""

import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32


class StopSignNode(Node):

    def __init__(self):
        super().__init__('stop_sign_node')

        # Relative topics, so the node also works inside a robot namespace
        image_topic = self.declare_parameter('image_topic', 'front_camera/image_raw').value
        info_topic = self.declare_parameter('info_topic', 'front_camera/camera_info').value
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', 'cmd_vel').value
        self.stop_robot = self.declare_parameter('stop_robot', True).value
        # The sign counts when it is at most this far from the camera [m]
        self.detect_distance = self.declare_parameter('detect_distance', 4.0).value
        # Height of the red area of the Gazebo stop_sign model [m]
        self.sign_height = self.declare_parameter('sign_height', 0.54).value
        self.required_frames = self.declare_parameter('required_frames', 3).value

        self.focal_length = None
        self.consecutive_hits = 0
        self.confirmed = False
        self.stopped = False

        self.create_subscription(
            CameraInfo, info_topic, self.info_callback, qos_profile_sensor_data)
        self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data)
        self.detected_pub = self.create_publisher(Bool, 'stop_sign_detected', 10)
        # Distance to the nearest sign [m], inf without a sign
        self.distance_pub = self.create_publisher(Float32, 'stop_sign_distance', 10)
        if self.stop_robot:
            self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
            # Publish zero velocity at 20 Hz once the sign has been confirmed
            self.create_timer(0.05, self.stop_callback)

        self.get_logger().info(
            f'Stop sign node started, detects signs up to {self.detect_distance:.1f} m')

    def info_callback(self, msg):
        self.focal_length = msg.k[4]

    def image_callback(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(
                f'Unsupported encoding: {msg.encoding}', throttle_duration_sec=5.0)
            return
        if not self.focal_length:
            self.get_logger().warn('Waiting for camera_info', throttle_duration_sec=5.0)
            return

        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        distance = self.sign_distance(frame)
        if distance is not None:
            self.get_logger().info(
                f'Stop sign {distance:.1f} m ahead', throttle_duration_sec=1.0)

        if distance is not None and distance <= self.detect_distance:
            self.consecutive_hits += 1
        else:
            self.consecutive_hits = 0

        was_confirmed = self.confirmed
        self.confirmed = self.consecutive_hits >= self.required_frames
        if self.confirmed and not was_confirmed:
            self.get_logger().info(f'Stop sign confirmed at {distance:.1f} m')
            self.stopped = True
        self.detected_pub.publish(Bool(data=self.confirmed))
        self.distance_pub.publish(
            Float32(data=float(distance) if distance is not None else math.inf))

    def sign_distance(self, frame):
        """Distance to the nearest stop sign in the image, or None."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Red wraps around the hue axis, so two ranges are needed
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, (0, 120, 50), (8, 255, 255)),
            cv2.inRange(hsv, (170, 120, 50), (180, 255, 255)))
        # Closing fills the white letters, opening removes single pixels
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best = 0
        for contour in contours:
            _, y, w, h = cv2.boundingRect(contour)
            above_camera = y + h / 2 < frame.shape[0] / 2
            # Seen from the side, the sign gets narrower but keeps its height
            sign_shape = h >= 12 and 0.5 <= w / h <= 1.3
            filled = cv2.contourArea(contour) >= 0.6 * w * h
            if above_camera and sign_shape and filled:
                best = max(best, h)
        return self.focal_length * self.sign_height / best if best else None

    def stop_callback(self):
        if self.stopped:
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = StopSignNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()