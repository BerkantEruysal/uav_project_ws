#!/usr/bin/env python3
# =============================================================================
#  Hunt Controller — Av İHA Kontrol Node'u
#
#  Av (hedef) İHA'yı PX4 offboard modda otonom uçurur.
#  Desteklenen uçuş desenleri:
#    - orbit    : Belirli bir merkez etrafında daire çizme
#    - waypoint : Tanımlı noktalar arasında git-gel
#    - random   : Rastgele heading değişiklikleri ile uçuş
#
#  Bu node, belirli bir PX4 instance'ına namespace'li topic'ler üzerinden
#  bağlanır (örn: /px4_2/fmu/in/...).
# =============================================================================

import math
import random as rand_mod

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)


class HuntController(Node):
    """Av İHA'yı offboard modda kontrol eden ROS 2 node'u."""

    # ── Uçuş durumları ─────────────────────────────────────────────────
    STATE_INIT = 0          # Başlangıç — PX4 ile bağlantı bekleniyor
    STATE_TAKEOFF = 1       # Takeoff modu bekleme ve Arm
    STATE_TAKEOFF_WAIT = 2  # Takeoff — hedef yüksekliğe çıkış bekleniyor
    STATE_PATTERN = 3       # Desen uçuşu (orbit/waypoint/random)

    def __init__(self):
        super().__init__('hunt_node')

        # ── Parametreleri tanımla ─────────────────────────────────────
        self.declare_parameter('px4_instance', 2)
        self.declare_parameter('flight_pattern', 'random')
        self.declare_parameter('orbit_radius', 120.0)
        self.declare_parameter('orbit_speed', 18.0)
        self.declare_parameter('orbit_center_x', 200.0)
        self.declare_parameter('orbit_center_y', 200.0)
        self.declare_parameter('altitude', -80.0)
        self.declare_parameter('takeoff_altitude', -50.0)
        self.declare_parameter('waypoints', [200.0, 200.0, 300.0, 100.0,
                                              400.0, 200.0, 300.0, 300.0])
        self.declare_parameter('random_area_size', 300.0)
        self.declare_parameter('random_heading_change', 0.3)
        self.declare_parameter('random_speed', 16.0)
        self.declare_parameter('auto_takeoff', True)

        # ── Parametreleri oku ─────────────────────────────────────────
        self.px4_instance = self.get_parameter('px4_instance').value
        self.flight_pattern = self.get_parameter('flight_pattern').value
        self.orbit_radius = self.get_parameter('orbit_radius').value
        self.orbit_speed = self.get_parameter('orbit_speed').value
        self.orbit_center_x = self.get_parameter('orbit_center_x').value
        self.orbit_center_y = self.get_parameter('orbit_center_y').value
        self.altitude = self.get_parameter('altitude').value
        self.takeoff_altitude = self.get_parameter('takeoff_altitude').value
        self.random_area_size = self.get_parameter('random_area_size').value
        self.random_heading_change = self.get_parameter('random_heading_change').value
        self.random_speed = self.get_parameter('random_speed').value
        self.auto_takeoff = self.get_parameter('auto_takeoff').value

        # Waypoints'i parse et (düz liste → [x,y] çiftleri)
        wp_flat = self.get_parameter('waypoints').value
        self.waypoints = []
        for i in range(0, len(wp_flat), 2):
            self.waypoints.append((wp_flat[i], wp_flat[i + 1]))

        # ── Topic namespace ───────────────────────────────────────────
        ns = f'/px4_{self.px4_instance}'
        self.get_logger().info(f'PX4 instance: {self.px4_instance} → namespace: {ns}')
        self.get_logger().info(f'Uçuş deseni: {self.flight_pattern}')

        # ── QoS profili (PX4 ile uyumlu) ──────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Publishers ────────────────────────────────────────────────
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode,
            f'{ns}/fmu/in/offboard_control_mode', qos)

        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            f'{ns}/fmu/in/trajectory_setpoint', qos)

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            f'{ns}/fmu/in/vehicle_command', qos)

        # ── Subscribers ───────────────────────────────────────────────
        self.vehicle_odometry_sub = self.create_subscription(
            VehicleOdometry,
            f'{ns}/fmu/out/vehicle_odometry',
            self.odometry_callback, qos)

        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            f'{ns}/fmu/out/vehicle_status_v2',
            self.status_callback, qos)

        # ── Durum değişkenleri ────────────────────────────────────────
        self.state = self.STATE_INIT
        self.vehicle_status = None
        self.vehicle_odometry = None
        self.offboard_setpoint_counter = 0

        # Orbit state
        self.orbit_angle = 0.0

        # Waypoint state
        self.current_waypoint_idx = 0

        # Random state
        self.random_target_x = None
        self.random_target_y = None
        self.random_target_z = None
        self.start_x = None
        self.start_y = None
        self.last_random_time = 0.0

        # target_system: PX4 instance + 1 (UXRCE_DDS_KEY ile eşleşir)
        self.target_system = self.px4_instance + 1

        # Retry sayaçları
        self.arm_retry_counter = 0
        self.takeoff_retry_counter = 0

        # ── 50 Hz timer (offboard mod için en az 2 Hz gerekli) ────────
        timer_period = 0.02  # 50 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info('Hunt Controller başlatıldı. PX4 bağlantısı bekleniyor...')

    # ─────────────────────────────────────────────────────────────────────
    #  SUBSCRIBER CALLBACK'LERİ
    # ─────────────────────────────────────────────────────────────────────

    def odometry_callback(self, msg: VehicleOdometry):
        """Araç konum ve hız bilgisini güncelle."""
        self.vehicle_odometry = msg

    def status_callback(self, msg: VehicleStatus):
        """Araç durumunu güncelle."""
        self.vehicle_status = msg

    # ─────────────────────────────────────────────────────────────────────
    #  ANA KONTROL DÖNGÜSÜ
    # ─────────────────────────────────────────────────────────────────────

    def timer_callback(self):
        """50 Hz'de çalışan ana kontrol döngüsü."""

        # PX4 henüz veri göndermiyorsa bekle
        if self.vehicle_status is None or self.vehicle_odometry is None:
            if self.offboard_setpoint_counter % 250 == 0:  # 5 saniyede bir log
                self.get_logger().info('PX4 verisi bekleniyor...')
            self.offboard_setpoint_counter += 1
            return

        # ── STATE_INIT: Bağlantı kurulana kadar bekle ─────────────────
        if self.state == self.STATE_INIT:
            # Sadece bağlantının sağlıklı sağlandığından emin ol
            self.offboard_setpoint_counter += 1

            if self.offboard_setpoint_counter >= 50:  # ~1 saniye (50 Hz'de)
                if self.auto_takeoff:
                    self.get_logger().info('Otomatik kalkış: TAKEOFF moduna geçiliyor...')
                    self.takeoff_retry_counter = 0
                    self.state = self.STATE_TAKEOFF
                else:
                    if self.offboard_setpoint_counter % 250 == 0:
                        self.get_logger().info('Otomatik kalkış kapalı. Bekleniyor...')

                    # Kullanıcı elle arm edip Takeoff yaparsa State atla
                    if self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                        self.state = self.STATE_TAKEOFF_WAIT
            return

        # ── STATE_TAKEOFF: Takeoff Moduna Geç ve Arm Et ───────────────
        if self.state == self.STATE_TAKEOFF:
            if self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF:
                self.takeoff_retry_counter += 1
                if self.takeoff_retry_counter % 50 == 0:
                    self.get_logger().info('TAKEOFF modu isteniyor...')
                    self.set_takeoff_mode()
            else:
                # Takeoff modundayız, şimdi ARM
                if self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                    self.arm_retry_counter += 1
                    if self.arm_retry_counter % 50 == 0:
                        self.get_logger().info('Araç ARM ediliyor (Takeoff için)...')
                        self.arm()
                else:
                    self.get_logger().info('✅ Araç arm edildi ve Takeoff başladı!')
                    self.state = self.STATE_TAKEOFF_WAIT
                    self.offboard_setpoint_counter = 0
            return

        # ── STATE_TAKEOFF_WAIT: Hedef yüksekliğe çıkışı bekle ──────────
        if self.state == self.STATE_TAKEOFF_WAIT:
            # Araç disarm olursa geri arm state'ine dön
            if self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.get_logger().warn('Araç disarm oldu! STATE_TAKEOFF\'a dönülüyor...')
                self.state = self.STATE_TAKEOFF
                self.arm_retry_counter = 0
                return

            current_z = self.vehicle_odometry.position[2]
            target_z = self.takeoff_altitude

            if self.offboard_setpoint_counter % 100 == 0:
                self.get_logger().info(
                    f'Takeoff devam ediyor... Mevcut yükseklik: {-current_z:.1f}m, '
                    f'Hedef: {-target_z:.1f}m')
            self.offboard_setpoint_counter += 1

            # Hedef yüksekliğe yaklaşıldı veya PX4 kendi Takeoff sonuna ulaşıp HOLD/LOITER moduna geçti
            takeoff_finished_by_px4 = (self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)

            if current_z < target_z + 5.0 or takeoff_finished_by_px4:  # negative is UP
                reason = "Hold moduna geçildi" if takeoff_finished_by_px4 else "Hedef yüksekliğe ulaşıldı"
                self.get_logger().info(
                    f'✅ Takeoff tamamlandı ({reason}, Yükseklik: {-current_z:.1f}m). '
                    f'Offboard moda geçiliyor ve desen uçuşu: {self.flight_pattern} başlıyor!')
                self.state = self.STATE_PATTERN
                self.arm_retry_counter = 0
            return

        # ── STATE_PATTERN: Desen uçuşu (Offboard Moduyla) ──────────────
        if self.state == self.STATE_PATTERN:
            self.publish_offboard_control_mode_position()

            # Offboard modunda olup olmadığımızı kontrol et, değilse yeniden iste
            if self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.arm_retry_counter += 1
                if self.arm_retry_counter % 50 == 0:
                    self.get_logger().info('Offboard mod kayboldu, tekrar OFFBOARD isteniyor...')
                    self.set_offboard_mode()
            
            # Seçilen uçuş desenini sürdür
            if self.flight_pattern == 'orbit':
                self.fly_orbit_pattern()
            elif self.flight_pattern == 'waypoint':
                self.fly_waypoint_pattern()
            elif self.flight_pattern == 'random':
                self.fly_random_pattern()
            else:
                self.get_logger().warn(f'Bilinmeyen desen: {self.flight_pattern}')
                self.fly_orbit_pattern()
            return

    # ─────────────────────────────────────────────────────────────────────
    #  UÇUŞ DESENLERİ
    # ─────────────────────────────────────────────────────────────────────

    def fly_orbit_pattern(self):
        """Belirli bir merkez etrafında daire çiz (position control)."""
        # Açıyı artır (50 Hz timer ile)
        # Hedef noktayı uçağın az ilerisinde tutarak daire çizmesini sağla
        angular_speed = self.orbit_speed / self.orbit_radius
        self.orbit_angle += angular_speed * 0.02  # dt = 0.02s

        if self.orbit_angle > 2 * math.pi:
            self.orbit_angle -= 2 * math.pi

        # Hedef pozisyon (Orbit merkezi etrafında)
        target_x = self.orbit_center_x + self.orbit_radius * math.cos(self.orbit_angle)
        target_y = self.orbit_center_y + self.orbit_radius * math.sin(self.orbit_angle)

        self.publish_position_setpoint(target_x, target_y, self.altitude, float('nan'))

    def fly_waypoint_pattern(self):
        """Tanımlı waypoint'ler arasında git-gel (position control)."""
        if not self.waypoints:
            self.get_logger().warn('Waypoint listesi boş!')
            return

        target = self.waypoints[self.current_waypoint_idx]
        current_x = self.vehicle_odometry.position[0]
        current_y = self.vehicle_odometry.position[1]

        dx = target[0] - current_x
        dy = target[1] - current_y
        dist = math.sqrt(dx * dx + dy * dy)

        # Waypoint'e ulaştıysak bir sonrakine geç
        if dist < 50.0:  # 50m tolerans (sabit kanatlı için)
            self.current_waypoint_idx = (self.current_waypoint_idx + 1) % len(self.waypoints)
            next_target = self.waypoints[self.current_waypoint_idx]
            self.get_logger().info(
                f'Waypoint #{self.current_waypoint_idx} hedefleniyor: '
                f'({next_target[0]:.0f}, {next_target[1]:.0f})')
            return

        self.publish_position_setpoint(target[0], target[1], self.altitude, float('nan'))

    def fly_random_pattern(self):
        """Rastgele waypoint'ler seçerek uçuş (position control), sanal 600m sınır içi."""
        current_x = self.vehicle_odometry.position[0]
        current_y = self.vehicle_odometry.position[1]

        if self.start_x is None:
            self.start_x = current_x
            self.start_y = current_y

        dist_to_target = 0.0
        if self.random_target_x is not None:
            dist_to_target = math.sqrt((self.random_target_x - current_x)**2 + (self.random_target_y - current_y)**2)

        now = self.get_clock().now().nanoseconds / 1e9
        time_since_last = now - self.last_random_time

        # Yeni hedef koşulları:
        #   1) Hedef henüz atanmamışsa
        #   2) Uçak hedefe 120m'den fazla yaklaştıysa (PX4 fixed-wing loiter yarıçapını aşacak tolerans)
        #   3) 30 saniyedir aynı hedefe gidiyorsak (zaman bazlı failsafe)
        needs_new_target = (
            self.random_target_x is None
            or dist_to_target < 120.0
            or time_since_last > 30.0
        )

        if needs_new_target:
            # Yeni hedef, şu anki konumdan en az 200m uzakta olmalı (kısa hop'ları engelle)
            MIN_DIST_FROM_CURRENT = 200.0
            BOUNDARY_RADIUS = 600.0
            max_attempts = 20

            for _ in range(max_attempts):
                angle = rand_mod.uniform(0, 2 * math.pi)
                r = rand_mod.uniform(100.0, BOUNDARY_RADIUS)  # Merkezden en az 100m
                candidate_x = self.start_x + r * math.cos(angle)
                candidate_y = self.start_y + r * math.sin(angle)

                dist_from_current = math.sqrt((candidate_x - current_x)**2 + (candidate_y - current_y)**2)
                if dist_from_current >= MIN_DIST_FROM_CURRENT:
                    break

            self.random_target_x = candidate_x
            self.random_target_y = candidate_y

            # Minimum yükseklik 30m, maksimum 60m
            self.random_target_z = -rand_mod.uniform(30.0, 60.0)
            self.last_random_time = now

            self.get_logger().info(
                f'🎯 Yeni rastgele hedef: ({self.random_target_x:.1f}, {self.random_target_y:.1f}, '
                f'Yükseklik: {-self.random_target_z:.1f}m, '
                f'Mesafe: {math.sqrt((self.random_target_x - current_x)**2 + (self.random_target_y - current_y)**2):.0f}m)')

        # Sürekli aynı komutu göndermek (50 Hz'de yayınlıyoruz) bile PX4'ü offboard modunda tutmak için YETERLİDİR.
        self.publish_position_setpoint(self.random_target_x, self.random_target_y, self.random_target_z, float('nan'))

    # ─────────────────────────────────────────────────────────────────────
    #  PUBLISH HELPERS
    # ─────────────────────────────────────────────────────────────────────

    def publish_offboard_control_mode_position(self):
        """Offboard control mode mesajı yayınla — position control (takeoff için)."""
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_pub.publish(msg)

    def publish_offboard_control_mode(self):
        """Offboard control mode mesajı yayınla — velocity control (desen uçuşu için)."""
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_pub.publish(msg)

    def publish_takeoff_setpoint(self):
        """Takeoff için position setpoint yayınla."""
        msg = TrajectorySetpoint()
        # Mevcut konumda yüksekliğe çık
        if self.vehicle_odometry is not None:
            msg.position[0] = self.vehicle_odometry.position[0]
            msg.position[1] = self.vehicle_odometry.position[1]
        else:
            msg.position[0] = 0.0
            msg.position[1] = 0.0
        msg.position[2] = self.takeoff_altitude
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)

    def publish_position_setpoint(self, x: float, y: float, z: float, yaw: float):
        """Position setpoint yayınla (NED frame)."""
        msg = TrajectorySetpoint()
        msg.position[0] = x
        msg.position[1] = y
        msg.position[2] = z
        msg.yaw = yaw
        # Velocity değerlerini NaN yap (position control)
        msg.velocity[0] = float('nan')
        msg.velocity[1] = float('nan')
        msg.velocity[2] = float('nan')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)

    # ─────────────────────────────────────────────────────────────────────
    #  PX4 KOMUTLARI
    # ─────────────────────────────────────────────────────────────────────

    def publish_vehicle_command(self, command: int, param1=0.0, param2=0.0,
                                 param3=0.0, param4=0.0, param5=0.0,
                                 param6=0.0, param7=0.0):
        """PX4'e VehicleCommand gönder."""
        msg = VehicleCommand()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(param3)
        msg.param4 = float(param4)
        msg.param5 = float(param5)
        msg.param6 = float(param6)
        msg.param7 = float(param7)
        msg.command = command
        msg.target_system = self.target_system
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

    def arm(self):
        """Aracı arm et."""
        self.get_logger().info(f'ARM komutu gönderiliyor (target_system={self.target_system})')
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0)

    def disarm(self):
        """Aracı disarm et."""
        self.get_logger().info('DISARM komutu gönderiliyor')
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0)

    def set_offboard_mode(self):
        """Offboard moda geç."""
        self.get_logger().info('OFFBOARD mod komutu gönderiliyor')
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,  # base mode
            param2=6.0)  # PX4 custom mode: offboard

    def set_takeoff_mode(self):
        """Takeoff moduna geç."""
        self.get_logger().info('TAKEOFF mod komutu gönderiliyor')
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,  # base mode (custom)
            param2=4.0,  # PX4 custom mode: AUTO
            param3=2.0)  # PX4 custom mode: TAKEOFF


def main(args=None):
    rclpy.init(args=args)

    node = HuntController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Kapatılıyor...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
