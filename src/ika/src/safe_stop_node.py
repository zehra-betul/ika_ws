#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import math

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


GUVENLI_MESAFE = 1.50
KONT_ACISI_DEG = 35.0


class SafeStopNode(Node):

    def __init__(self):
        super().__init__('safe_stop_node')

        self.on_mesafe = float('inf')

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, sensor_qos
        )

        # Teleop'tan gelen ham komut (cmd_vel_raw)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_vel_callback, 10
        )

        # Gazebo'nun dinlediği topic (cmd_vel)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.get_logger().info(
            f'SafeStopNode başlatıldı. Güvenli mesafe: {GUVENLI_MESAFE} m\n'
            f'Dinliyor: /cmd_vel_raw → Yayınlıyor: /cmd_vel'
        )

    def scan_callback(self, msg: LaserScan):
        pencere_rad = math.radians(KONT_ACISI_DEG)
        en_yakin = float('inf')

        for i, mesafe in enumerate(msg.ranges):
            aci = msg.angle_min + i * msg.angle_increment
            while aci >  math.pi: aci -= 2 * math.pi
            while aci < -math.pi: aci += 2 * math.pi

            if abs(aci) > pencere_rad:
                continue
            if not math.isfinite(mesafe) or mesafe <= 0:
                continue
            if mesafe < msg.range_min or mesafe > msg.range_max:
                continue
            if mesafe < en_yakin:
                en_yakin = mesafe

        self.on_mesafe = en_yakin

        # self.get_logger().info(
        #     f'Ön mesafe: {en_yakin:.3f} m',
        #     throttle_duration_sec=1.0
        # )

        if en_yakin < GUVENLI_MESAFE:
            self.get_logger().warn(
                # f'Engel çok yakın! {en_yakin:.3f} m',
                # throttle_duration_sec=0.5
                'Engel tespit edildi!',
                throttle_duration_sec=0.5
            )

    def cmd_vel_callback(self, msg: Twist):
        if msg.linear.x > 0.0 and self.on_mesafe < GUVENLI_MESAFE:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(
                # f'ENGELLENDİ! Mesafe: {self.on_mesafe:.3f} m',
                # throttle_duration_sec=0.5
                f'Araç durduruldu!',
                throttle_duration_sec=0.5
            )
        else:
            self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafeStopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()