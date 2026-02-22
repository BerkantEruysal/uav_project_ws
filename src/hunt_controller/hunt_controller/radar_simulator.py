#!/usr/bin/env python3
# =============================================================================
#  Radar Simulator — Av İHA Konum Yayını (Gürültülü)
#
#  Av İHA'nın VehicleOdometry verisini okuyarak üzerine Gauss gürültüsü
#  ekleyip 1 Hz frekansta /radar/target_pos topic'ine yayınlar.
#
#  Bu node, gerçekçi bir radar sensör modeli simüle eder:
#    - 1 Hz güncelleme frekansı (gerçek radarların tipik oranı)
#    - Gauss dağılımlı ölçüm gürültüsü (σ_xy, σ_z parametrik)
#    - Odometry yoksa publish yapmaz (sensör kapsamı dışı)
#
#  Çıktı formatı: geometry_msgs/PointStamped (NED frame)
#    - point.x → North (m)
#    - point.y → East  (m)
#    - point.z → Down  (m)
# =============================================================================

import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleOdometry
from geometry_msgs.msg import PointStamped


class RadarSimulator(Node):
    """Av İHA konumunu gürültülü olarak yayınlayan radar simülatörü."""

    def __init__(self):
        super().__init__('radar_simulator')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('target_px4_instance', 2)
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('noise_std_xy', 15.0)   # Yatay gürültü σ (m)
        self.declare_parameter('noise_std_z', 10.0)     # Dikey gürültü σ (m)
        self.declare_parameter('output_topic', '/radar/target_pos')

        self.target_instance = self.get_parameter('target_px4_instance').value
        self.publish_rate = self.get_parameter('publish_rate_hz').value
        self.noise_std_xy = self.get_parameter('noise_std_xy').value
        self.noise_std_z = self.get_parameter('noise_std_z').value
        self.output_topic = self.get_parameter('output_topic').value

        # ── Topic namespace ───────────────────────────────────────────────
        ns = f'/px4_{self.target_instance}'

        # ── QoS profili (PX4 ile uyumlu — BEST_EFFORT) ────────────────────
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Subscriber: Av İHA odometry ───────────────────────────────────
        self.odom_sub = self.create_subscription(
            VehicleOdometry,
            f'{ns}/fmu/out/vehicle_odometry',
            self.odometry_callback,
            qos_px4
        )

        # ── Publisher: Radar çıktısı (RELIABLE — interceptor ile uyumlu) ──
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.radar_pub = self.create_publisher(
            PointStamped,
            self.output_topic,
            qos_reliable
        )

        # ── Durum değişkenleri ────────────────────────────────────────────
        self.latest_position = None  # [x, y, z] NED

        # ── Timer: 1 Hz (yapılandırılabilir) ──────────────────────────────
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f'Radar Simulator başlatıldı — '
            f'Kaynak: {ns}/fmu/out/vehicle_odometry, '
            f'Çıktı: {self.output_topic} @ {self.publish_rate} Hz, '
            f'Gürültü σ_xy={self.noise_std_xy}m, σ_z={self.noise_std_z}m'
        )

    # ─────────────────────────────────────────────────────────────────────
    #  CALLBACK'LER
    # ─────────────────────────────────────────────────────────────────────

    def odometry_callback(self, msg: VehicleOdometry):
        """Av İHA'nın en son konumunu kaydet."""
        self.latest_position = [
            msg.position[0],  # North
            msg.position[1],  # East
            msg.position[2],  # Down
        ]

    def timer_callback(self):
        """1 Hz'de gürültülü konum yayınla."""
        if self.latest_position is None:
            # Henüz odometry gelmedi — publish yapma
            return

        # Gauss gürültüsü ekle
        noisy_x = self.latest_position[0] + random.gauss(0, self.noise_std_xy)
        noisy_y = self.latest_position[1] + random.gauss(0, self.noise_std_xy)
        noisy_z = self.latest_position[2] + random.gauss(0, self.noise_std_z)

        # PointStamped mesajı oluştur
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map_ned'
        msg.point.x = float(noisy_x)
        msg.point.y = float(noisy_y)
        msg.point.z = float(noisy_z)

        self.radar_pub.publish(msg)

        self.get_logger().debug(
            f'Radar yayını: [{noisy_x:.1f}, {noisy_y:.1f}, {noisy_z:.1f}] '
            f'(gerçek: [{self.latest_position[0]:.1f}, '
            f'{self.latest_position[1]:.1f}, {self.latest_position[2]:.1f}])'
        )


def main(args=None):
    rclpy.init(args=args)

    node = RadarSimulator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Radar Simulator kapatılıyor...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
