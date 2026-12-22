#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class StopSignNode(Node):
    def __init__(self):
        super().__init__('stop_sign_node')

        # Relative topics, so the node also works inside a robot namespace
        self.declare_parameter('image_topic', 'front_camera/image_raw')
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        # Red area ratio at which the vehicle stops (tuned by hand in simulation)
        self.declare_parameter('min_area_ratio', 0.029)
        self.declare_parameter('required_frames', 3)

        image_topic = self.get_parameter('image_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.min_area_ratio = self.get_parameter('min_area_ratio').value
        self.required_frames = self.get_parameter('required_frames').value

        self.image_sub = self.create_subscription(
            Image, image_topic, self.image_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.detected_pub = self.create_publisher(Bool, 'stop_sign_detected', 10)

        # Publish zero velocity at 20 Hz once the sign has been confirmed
        self.stop_timer = self.create_timer(0.05, self.stop_callback)

        self.consecutive_hits = 0
        self.stopped = False

        self.get_logger().info('Stop sign node started, waiting for images')

    def image_callback(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(
                f'Unsupported encoding: {msg.encoding}', throttle_duration_sec=5.0)
            return

        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        area_ratio = self.detect_red_area_ratio(frame)
        found = area_ratio >= self.min_area_ratio

        self.get_logger().info(
            f'Red area ratio: {area_ratio:.4f}', throttle_duration_sec=1.0)

        if found:
            self.consecutive_hits += 1
        else:
            self.consecutive_hits = 0

        if self.consecutive_hits >= self.required_frames and not self.stopped:
            self.stopped = True
            self.get_logger().info('Stop sign detected, stopping the vehicle')

        self.detected_pub.publish(Bool(data=self.stopped))

    def detect_red_area_ratio(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Red wraps around the hue axis, so two ranges are needed
        lower1 = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
        lower2 = cv2.inRange(hsv, (170, 120, 70), (180, 255, 255))
        mask = cv2.bitwise_or(lower1, lower2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return 0.0

        largest = max(contours, key=cv2.contourArea)
        return cv2.contourArea(largest) / float(frame.shape[0] * frame.shape[1])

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
    rclpy.shutdown()


if __name__ == '__main__':
    main()