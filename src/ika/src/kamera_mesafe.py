#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2
import numpy as np
import mediapipe as mp

class KameraMesafe(Node):
    def __init__(self):
        super().__init__('kamera_mesafe')
        
        self.bridge = CvBridge()
        self.depth_image = None
        
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=2,
            min_detection_confidence=0.7
        )
        self.mp_draw = mp.solutions.drawing_utils
        
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.color_callback, 10)
        self.create_subscription(Image, '/camera/camera/depth/image_rect_raw', self.depth_callback, 10)
        
        self.mesafe_pub = self.create_publisher(Float32, '/el_mesafe', 10)
        self.goruntu_pub = self.create_publisher(Image, '/el_goruntu', 10)
        
        self.get_logger().info('Kamera Mesafe Node başlatıldı!')

    def depth_callback(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def color_callback(self, msg):
        if self.depth_image is None:
            return
        
        # Kamera rgb8 gönderiyor, direkt al
        color_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        h, w, _ = color_image.shape
        dh, dw = self.depth_image.shape

        results = self.hands.process(color_image)  # mediapipe rgb bekliyor
        
        # Görüntüye çizmek için bgr'ye çevir
        display_image = cv2.cvtColor(color_image, cv2.COLOR_RGB2BGR)

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                cx = int(hand_landmarks.landmark[9].x * w)
                cy = int(hand_landmarks.landmark[9].y * h)
                
                dx = int(hand_landmarks.landmark[9].x * dw)
                dy = int(hand_landmarks.landmark[9].y * dh)
                
                cx = max(0, min(cx, w - 1))
                cy = max(0, min(cy, h - 1))
                dx = max(0, min(dx, dw - 1))
                dy = max(0, min(dy, dh - 1))
                
                depth_val = self.depth_image[dy, dx]
                mesafe = float(depth_val) / 1000.0
                
                self.mesafe_pub.publish(Float32(data=mesafe))
                self.get_logger().info(f'El mesafesi: {mesafe:.2f} metre')
                
                self.mp_draw.draw_landmarks(display_image, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                cv2.circle(display_image, (cx, cy), 10, (0, 255, 0), -1)
                cv2.putText(display_image, f'{mesafe:.2f} m', (cx - 30, cy - 20),
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        
        out_msg = self.bridge.cv2_to_imgmsg(display_image, encoding='bgr8')
        out_msg.header = msg.header
        self.goruntu_pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = KameraMesafe()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()