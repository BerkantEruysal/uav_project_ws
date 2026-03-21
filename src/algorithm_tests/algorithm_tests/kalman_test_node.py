#!/usr/bin/env python3

import os
import csv
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import VehicleOdometry
from datetime import datetime

# Python paketini dahil ediyoruz
from estimator_utils.kalman_filter import LinearKalmanFilter

class KalmanTestNode(Node):
    def __init__(self):
        super().__init__('kalman_test_node')

        # Log klasörünün yollarını oluştur
        home_dir = os.path.expanduser('~')
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        
        # Test log klasörü
        self.base_log_dir = os.path.join(home_dir, 'uav_project_ws', 'logs', 'test', f'test_log_{timestamp}')
        os.makedirs(self.base_log_dir, exist_ok=True)
        
        # Base CSV dosya yolu
        self.base_csv_path = os.path.join(self.base_log_dir, 'base_data.csv')
        
        # Normal Kalman klasörü ve dosya yolu
        kalman_dir = os.path.join(self.base_log_dir, 'normal_kalman')
        os.makedirs(kalman_dir, exist_ok=True)
        self.filtered_csv_path = os.path.join(kalman_dir, 'normal_kalman_filtered.csv')
        
        # Base CSV dosyasını oluşturup başlıkları yazalım
        with open(self.base_csv_path, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['Timestamp', 'True_X', 'True_Y', 'True_Z', 'Noisy_X', 'Noisy_Y', 'Noisy_Z'])
            
        # Filtrelenmiş CSV dosyasını oluşturup başlıkları yazalım
        with open(self.filtered_csv_path, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['Timestamp', 'True_X', 'True_Y', 'True_Z', 'Noisy_X', 'Noisy_Y', 'Noisy_Z', 'Filtered_X', 'Filtered_Y', 'Filtered_Z'])
        
        self.get_logger().info(f'Log klasörü oluşturuldu: {self.base_log_dir}')

        # ── QoS Profilleri ─────────────────────────────────────
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # ── Abonelikler ────────────────────────────────────────
        # 1. Gerçek Odemetri (Yer Doğrusu - Ground Truth)
        self.true_odom_sub = self.create_subscription(
            VehicleOdometry,
            '/px4_2/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos_px4
        )

        # 2. Gürültülü Radar Verisi (1 Hz geliyor)
        self.radar_sub = self.create_subscription(
            PointStamped,
            '/radar/target_pos',
            self.radar_callback,
            qos_reliable
        )

        # ── Filtre Tanımlaması ─────────────────────────────────
        # Ölçüm gürültüsü radar_simulator.py (varsayılan 15.0m) değerine göre girildi
        self.kf = LinearKalmanFilter(measurement_noise_std=15.0)

        # Durum Değişkenleri
        self.latest_true_pos = None

        self.get_logger().info("Kalman Test Node Başlatıldı. Radar verileri dinleniyor...")

    def odom_callback(self, msg: VehicleOdometry):
        # Gerçek konumu kaydet (NED frame)
        self.latest_true_pos = [msg.position[0], msg.position[1], msg.position[2]]

    def radar_callback(self, msg: PointStamped):
        # Radar verisi geldiğinde, zamanı saniye cinsinden al
        current_time = msg.header.stamp.sec + (msg.header.stamp.nanosec / 1e9)
        
        # Gürültülü veriler
        noisy_x = msg.point.x
        noisy_y = msg.point.y
        noisy_z = msg.point.z
        
        # Filtreleme adımı
        filtered_x, filtered_y, filtered_z = self.kf.update(noisy_x, noisy_y, noisy_z, current_time)
        
        # Eğer henüz odom verisi gelmediyse, log'a ne kaydedeceğiz?
        if self.latest_true_pos is None:
            self.get_logger().warn("Radar verisi geldi ancak henüz gercek odom verisi yok.")
            return
            
        true_x, true_y, true_z = self.latest_true_pos
        
        # Dosyalara yazdır
        with open(self.base_csv_path, mode='a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow([
                f"{current_time:.4f}",
                f"{true_x:.4f}", f"{true_y:.4f}", f"{true_z:.4f}",
                f"{noisy_x:.4f}", f"{noisy_y:.4f}", f"{noisy_z:.4f}"
            ])
            
        with open(self.filtered_csv_path, mode='a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow([
                f"{current_time:.4f}",
                f"{true_x:.4f}", f"{true_y:.4f}", f"{true_z:.4f}",
                f"{noisy_x:.4f}", f"{noisy_y:.4f}", f"{noisy_z:.4f}",
                f"{filtered_x:.4f}", f"{filtered_y:.4f}", f"{filtered_z:.4f}"
            ])
            
        self.get_logger().debug(f"Logged 1 hz verisi. Filtered: {filtered_x:.1f}, {filtered_y:.1f}, {filtered_z:.1f}")

def main(args=None):
    rclpy.init(args=args)
    node = KalmanTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Kalman Test Node kapatılıyor...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
