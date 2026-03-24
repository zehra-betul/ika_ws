#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class KupHareket(Node):
    def __init__(self):
        super().__init__('kup_hareket_node')
 
        self.publisher_ = self.create_publisher(Twist, '/kup_cmd_vel', 10)
        
        self.timer_publish = self.create_timer(0.1, self.publish_callback)
        
        self.timer_change = self.create_timer(15.0, self.change_direction_callback)
        
        self.hiz = 0.2 

    def publish_callback(self):
        msg = Twist()
        msg.linear.y = self.hiz 
        msg.linear.x = 0.0
        msg.linear.z = 0.0
        msg.angular.z = 0.0
        self.publisher_.publish(msg)

    def change_direction_callback(self):
        self.hiz *= -1  

def main(args=None):
    rclpy.init(args=args)
    node = KupHareket()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        stop_msg = Twist()
        node.publisher_.publish(stop_msg)
        node.get_logger().info('Küp durduruldu.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()