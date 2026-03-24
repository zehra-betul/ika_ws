#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class KupHareket(Node):
    def __init__(self):
        super().__init__('kup_hareket_node')
        
        # Küpün dinlediği topic (SDF içindeki remapping ile aynı olmalı)
        self.publisher_ = self.create_publisher(Twist, '/kup_cmd_vel', 10)
        
        # Hız verisini her 0.1 saniyede bir gönder (10Hz) - Daha akıcı hareket sağlar
        self.timer_publish = self.create_timer(0.1, self.publish_callback)
        
        # Yönü her 3 saniyede bir değiştir (3 metre gitmesi için)
        self.timer_change = self.create_timer(3.0, self.change_direction_callback)
        
        self.hiz = 0.5  # m/s cinsinden hız
        self.get_logger().info('Küp hareket kontrolü başlatıldı. Y ekseninde devriye atılıyor...')

    def publish_callback(self):
        msg = Twist()
        msg.linear.y = self.hiz  # Sadece Y ekseninde hareket
        msg.linear.x = 0.0
        msg.linear.z = 0.0
        msg.angular.z = 0.0
        self.publisher_.publish(msg)

    def change_direction_callback(self):
        self.hiz *= -1  # Hızı tersine çevir (0.5 ise -0.5 yap)
        direction = "İLERİ" if self.hiz > 0 else "GERİ"
        self.get_logger().info(f'Yön değiştirildi: {direction}')

def main(args=None):
    rclpy.init(args=args)
    node = KupHareket()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Kapatırken küpü durdur
        stop_msg = Twist()
        node.publisher_.publish(stop_msg)
        node.get_logger().info('Küp durduruldu.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()