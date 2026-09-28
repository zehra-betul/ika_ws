#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import math

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped


GUVENLI_MESAFE      = 1.5
YAVASLA_MESAFE      = 2.5
YAN_GUVENLI_MESAFE  = 0.5 #0.8
ARKA_GUVENLI_MESAFE = 0.8
ARKA_ACI_DEG        = 40.0

ON_ACI_DEG      = 40.0
ON_SAG_ACI_DEG  = 80.0
ON_SOL_ACI_DEG  = 80.0

GERI_GIT_SURE   = 2.0
GERI_GIT_HIZ    = -0.2
DONMEK_ICIN_MIN_ON_MESAFE = 1.8 #2.5  


class SafeStopNode(Node):

    def __init__(self):
        super().__init__('safe_stop_node')

        self.on_mesafe      = float('inf')
        self.on_sag_mesafe  = float('inf')
        self.on_sol_mesafe  = float('inf')
        self.arka_mesafe    = float('inf')
        self.engel_durumu   = False
        self.geri_gidiliyor = False
        self.geri_timer     = None

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, sensor_qos
        )
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_vel_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.get_logger().info(
            f'SafeStopNode başlatıldı.\n'
            f'Güvenli mesafe: {GUVENLI_MESAFE} m\n'
            f'Yavaşlama mesafesi: {YAVASLA_MESAFE} m\n'
            f'Dinliyor: /cmd_vel_raw → Yayınlıyor: /cmd_vel'
        )

    def geri_git_baslat(self):
        if self.geri_gidiliyor:
            return
        self.geri_gidiliyor = True
        self.engel_durumu   = False
        self.get_logger().warn('Geri gidiliyor...')
        if self.geri_timer is not None:
            self.geri_timer.cancel()
        self.geri_timer = self.create_timer(GERI_GIT_SURE, self.geri_gitmeyi_durdur)

    def geri_gitmeyi_durdur(self):
        self.geri_gidiliyor = False
        self.engel_durumu   = False
        if self.geri_timer is not None:
            self.geri_timer.cancel()
            self.geri_timer = None
        self.cmd_pub.publish(Twist())
        self.get_logger().info('Geri gitme tamamlandı.')

    def scan_callback(self, msg: LaserScan):
        on_pencere = math.radians(ON_ACI_DEG)
        on_sag_min = math.radians(-ON_SAG_ACI_DEG)
        on_sag_max = math.radians(-ON_ACI_DEG)
        on_sol_min = math.radians(ON_ACI_DEG)
        on_sol_max = math.radians(ON_SOL_ACI_DEG)
        arka_sinir = math.radians(180.0 - ARKA_ACI_DEG)

        en_yakin_on     = float('inf')
        en_yakin_on_sag = float('inf')
        en_yakin_on_sol = float('inf')
        en_yakin_arka   = float('inf')

        for i, mesafe in enumerate(msg.ranges):
            aci = msg.angle_min + i * msg.angle_increment
            while aci >  math.pi: aci -= 2 * math.pi
            while aci < -math.pi: aci += 2 * math.pi

            if not math.isfinite(mesafe) or mesafe <= 0:
                continue
            if mesafe < msg.range_min or mesafe > msg.range_max:
                continue

            if abs(aci) <= on_pencere:
                en_yakin_on = min(en_yakin_on, mesafe)
            if on_sag_min <= aci <= on_sag_max:
                en_yakin_on_sag = min(en_yakin_on_sag, mesafe)
            if on_sol_min <= aci <= on_sol_max:
                en_yakin_on_sol = min(en_yakin_on_sol, mesafe)
            if abs(aci) >= arka_sinir:
                en_yakin_arka = min(en_yakin_arka, mesafe)

        self.on_mesafe     = en_yakin_on
        self.on_sag_mesafe = en_yakin_on_sag
        self.on_sol_mesafe = en_yakin_on_sol
        self.arka_mesafe   = en_yakin_arka

        if min(en_yakin_on, en_yakin_on_sag, en_yakin_on_sol) < GUVENLI_MESAFE:
            self.get_logger().warn(
                f'Engel! Ön:{en_yakin_on:.2f}m  '
                f'Ön-Sağ:{en_yakin_on_sag:.2f}m  '
                f'Ön-Sol:{en_yakin_on_sol:.2f}m',
                throttle_duration_sec=0.5
            )

    def cmd_vel_callback(self, msg: Twist):
        on_engel     = self.on_mesafe     < GUVENLI_MESAFE
        on_sag_engel = self.on_sag_mesafe < YAN_GUVENLI_MESAFE
        on_sol_engel = self.on_sol_mesafe < YAN_GUVENLI_MESAFE
        arka_engel   = self.arka_mesafe   < ARKA_GUVENLI_MESAFE
        yavasla      = self.on_mesafe     < YAVASLA_MESAFE
        donmek_icin_yer_var = self.on_mesafe > DONMEK_ICIN_MIN_ON_MESAFE

        # Geri gitme modunda Nav2'yi yoksay
        if self.geri_gidiliyor:
            if arka_engel:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    'Geri giderken arka engel! Duruldu.',
                    throttle_duration_sec=0.5
                )
            else:
                yeni = Twist()
                yeni.linear.x = GERI_GIT_HIZ
                self.cmd_pub.publish(yeni)
                self.get_logger().info(
                    f'Geri gidiliyor. Arka: {self.arka_mesafe:.2f}m',
                    throttle_duration_sec=1.0
                )
            return

        if msg.linear.x > 0.0:

            # Önde engel → geri git
            if on_engel:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    f'Ön engel: {self.on_mesafe:.2f}m — geri gidiliyor.',
                    throttle_duration_sec=0.5
                )
                self.geri_git_baslat()
                return

            # Her iki yanda engel → geri git
            if on_sag_engel and on_sol_engel:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    'Her iki yan engel — geri gidiliyor.',
                    throttle_duration_sec=0.5
                )
                self.geri_git_baslat()
                return

            # Yavaşlama bölgesi, yanlar temiz
            if yavasla and not on_sag_engel and not on_sol_engel:
                yeni = Twist()
                yeni.linear.x  = msg.linear.x * (self.on_mesafe / YAVASLA_MESAFE)
                yeni.angular.z = msg.angular.z
                self.cmd_pub.publish(yeni)
                self.get_logger().info(
                    f'Yavaşlıyor. Ön: {self.on_mesafe:.2f}m',
                    throttle_duration_sec=1.0
                )
                return

            # Sağda engel — önde yeterli alan varsa sola dön, yoksa geri git
            if on_sag_engel and not on_sol_engel:
                if donmek_icin_yer_var:
                    yeni = Twist()
                    yeni.linear.x  = msg.linear.x * 0.5
                    yeni.angular.z = 0.5
                    self.cmd_pub.publish(yeni)
                    self.get_logger().warn(
                        f'Ön-sağ engel, sola dönülüyor. Ön: {self.on_mesafe:.2f}m',
                        throttle_duration_sec=0.5
                    )
                else:
                    self.cmd_pub.publish(Twist())
                    self.get_logger().warn(
                        f'Ön-sağ engel ama alan yok — geri gidiliyor. Ön: {self.on_mesafe:.2f}m',
                        throttle_duration_sec=0.5
                    )
                    self.geri_git_baslat()
                return

            # Solda engel — önde yeterli alan varsa sağa dön, yoksa geri git
            if on_sol_engel and not on_sag_engel:
                if donmek_icin_yer_var:
                    yeni = Twist()
                    yeni.linear.x  = msg.linear.x * 0.5
                    yeni.angular.z = -0.5
                    self.cmd_pub.publish(yeni)
                    self.get_logger().warn(
                        f'Ön-sol engel, sağa dönülüyor. Ön: {self.on_mesafe:.2f}m',
                        throttle_duration_sec=0.5
                    )
                else:
                    self.cmd_pub.publish(Twist())
                    self.get_logger().warn(
                        f'Ön-sol engel ama alan yok — geri gidiliyor. Ön: {self.on_mesafe:.2f}m',
                        throttle_duration_sec=0.5
                    )
                    self.geri_git_baslat()
                return

        # Dar alanda spin engelle
        if msg.linear.x == 0.0 and abs(msg.angular.z) > 0.1:
            if on_sag_engel or on_sol_engel:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    'Dar alanda spin engellendi!',
                    throttle_duration_sec=0.5
                )
                return

        self.engel_durumu = False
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