#ifndef INTERCEPTOR_CONTROL__INTERCEPTOR_CONTROL_NODE_HPP_
#define INTERCEPTOR_CONTROL__INTERCEPTOR_CONTROL_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

// PX4 messages (via XRCE-DDS)
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <Eigen/Dense>
#include <string>
#include <chrono>

namespace interceptor_control
{

// ═══════════════════════════════════════════════════════════════════════════════
//  FSM States
// ═══════════════════════════════════════════════════════════════════════════════
enum class State {
  TAKEOFF,            // Request PX4 takeoff mode and arm
  TAKEOFF_WAIT,       // Wait until target altitude is reached
  ORBIT_PATROL,       // Loiter around a fixed point — waiting for target
  RADAR_INTERCEPT,    // Guided by radar (0.25 Hz) + linear predictor
  VISUAL_INTERCEPT    // Terminal guidance via Proportional Navigation (YOLO)
};

/**
 * @brief InterceptorControlNode — Fixed-wing intercept guidance & control.
 *
 * Implements a 5-state FSM:
 *   0. TAKEOFF         – PX4 takeoff mode ile otomatik kalkış
 *   1. TAKEOFF_WAIT    – Hedef irtifaya ulaşılmasını bekle
 *   2. ORBIT_PATROL    – circle a waypoint until a target appears
 *   3. RADAR_INTERCEPT – chase predicted target position (radar @ 1 Hz)
 *   4. VISUAL_INTERCEPT – Pure Proportional Navigation using camera LOS rate
 *
 * Outputs VehicleAttitudeSetpoint (roll/pitch/yaw quaternion + thrust)
 * at 50 Hz in Offboard attitude mode.
 */
class InterceptorControlNode : public rclcpp::Node
{
public:
  explicit InterceptorControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ── Main control loop (50 Hz timer) ────────────────────────────────────────
  void control_loop();

  // ── FSM logic ──────────────────────────────────────────────────────────────
  void update_fsm();
  void execute_orbit_patrol();
  void execute_radar_intercept();
  void execute_visual_intercept();

  // ── Guidance ───────────────────────────────────────────────────────────────

  /**
   * @brief Pure Proportional Navigation (PPN)
   *
   * PPN law:  a_cmd = N · V_c · λ̇
   *   N     = navigation constant (typically 3–5)
   *   V_c   = closing velocity (approach speed toward target)
   *   λ̇    = LOS (Line-of-Sight) rate
   *
   * The LOS rate is computed from pixel error change (vision) or
   * the 3D LOS vector change (radar).
   *
   * Output: lateral acceleration → roll angle
   *   φ = atan(a_cmd / g)     (coordinated turn assumption)
   *   Clamped to ±max_roll_rad_
   */
  double compute_pn_roll_from_vision();
  double compute_pn_roll_from_radar();

  /**
   * @brief Linear predictor for radar target between updates (every 4 s).
   *
   * Estimates current target position using constant-velocity model:
   *   pos_predicted = pos_last + vel_est · Δt
   *   vel_est = (pos_last − pos_prev) / (t_last − t_prev)
   */
  Eigen::Vector3d predict_target_position();

  /**
   * @brief Adaptive thrust with bank-angle compensation.
   *
   * As the aircraft banks harder, induced drag increases and the vertical
   * component of lift decreases → altitude loss.
   *
   * Compensation formula:
   *   T_cmd = T_cruise + k_bank · (1/cos(φ) − 1)
   *
   * The (1/cos(φ) − 1) term grows sharply above 45° bank, adding extra
   * throttle exactly when it's needed most.
   */
  double compute_thrust(double roll_rad) const;

  /**
   * @brief Adaptive reference airspeed based on distance to target.
   *
   * Strategy: approach fast, then slow down near the target to avoid
   * overshooting.
   *
   *   dist > 500 m  → V_ref = high_speed  (e.g. 20 m/s)
   *   dist < 100 m  → V_ref = match_speed (e.g. 12 m/s)
   *   in between    → linear interpolation
   */
  double compute_reference_speed(double distance_to_target) const;

  // ── Publishing helpers ──────────────────────────────────────────────────────
  void publish_attitude_setpoint(double roll_rad, double pitch_rad,
                                 double yaw_rad, double thrust);
  void publish_offboard_control_mode();
  void publish_vehicle_command(uint16_t command, float param1 = 0.0f,
                               float param2 = 0.0f, float param3 = 0.0f);

  // ── PX4 mode helpers ───────────────────────────────────────────────────────
  void set_takeoff_mode();
  void arm();

  // ── Callbacks ──────────────────────────────────────────────────────────────
  void odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void vision_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void radar_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);

  // ── Utility ────────────────────────────────────────────────────────────────
  /**
   * @brief Convert Euler angles (roll, pitch, yaw) to quaternion (w, x, y, z).
   *        Uses Eigen's AngleAxis composition: Yaw(Z) · Pitch(Y) · Roll(X).
   */
  static Eigen::Quaterniond euler_to_quaternion(double roll, double pitch, double yaw);

  /** @brief Get monotonic time in seconds (for dt calculations). */
  double now_sec();

  // ═══════════════════════════════════════════════════════════════════════════
  //  ROS Interface
  // ═══════════════════════════════════════════════════════════════════════════

  // Publishers
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr
    offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitudeSetpoint>::SharedPtr
    attitude_sp_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr
    vehicle_cmd_pub_;

  // Subscribers
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr
    odometry_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr
    status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
    vision_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
    radar_sub_;

  // Timer (50 Hz control loop)
  rclcpp::TimerBase::SharedPtr control_timer_;

  // ═══════════════════════════════════════════════════════════════════════════
  //  Parameters
  // ═══════════════════════════════════════════════════════════════════════════

  // --- PN guidance ---
  double pn_constant_;           // Navigation constant N (default 3.0)
  double max_roll_rad_;          // Max bank angle in radians

  // --- Timeouts ---
  double vision_timeout_s_;      // Seconds before vision is considered lost
  double radar_timeout_s_;       // Seconds before radar is considered lost

  // --- Takeoff ---
  bool auto_takeoff_ = true;
  double takeoff_altitude_m_ = 50.0;   // hedef kalkış irtifası (pozitif m)

  // --- Orbit patrol ---
  double orbit_radius_m_;
  double orbit_altitude_m_;
  double orbit_speed_mps_;
  Eigen::Vector3d orbit_center_; // NED frame orbit center (set on first odom)

  // --- Throttle ---
  double cruise_thrust_;
  double bank_compensation_gain_;

  // --- Speed management ---
  double high_speed_mps_;
  double match_speed_mps_;
  double speed_transition_dist_m_;
  double speed_match_dist_m_;

  // --- Camera intrinsics (for vision PN) ---
  int image_width_;
  int image_height_;
  double camera_hfov_rad_;

  // --- PX4 namespace ---
  std::string vehicle_namespace_;
  uint8_t target_system_ = 1;    // MAVLink target_system (computed: instance+1)

  // ═══════════════════════════════════════════════════════════════════════════
  //  State Variables
  // ═══════════════════════════════════════════════════════════════════════════

  State current_state_ = State::TAKEOFF;  // auto_takeoff ise TAKEOFF'tan başla

  // --- Vehicle state (from VehicleOdometry) ---
  Eigen::Vector3d position_ned_{0, 0, 0};   // NED position [m]
  Eigen::Vector3d velocity_ned_{0, 0, 0};   // NED velocity [m/s]
  Eigen::Quaterniond attitude_q_{1, 0, 0, 0};
  double current_yaw_ = 0.0;
  double airspeed_ = 0.0;                    // magnitude of velocity
  bool odom_received_ = false;

  // --- PX4 status ---
  uint8_t nav_state_ = 0;
  uint8_t arming_state_ = 0;
  bool offboard_requested_ = false;
  int offboard_setpoint_counter_ = 0;        // count setpoints before arm

  // --- Takeoff state ---
  int takeoff_retry_counter_ = 0;
  int arm_retry_counter_ = 0;

  // --- Vision target ---
  double vision_u_ = 0.0;                   // pixel x of target center
  double vision_v_ = 0.0;                   // pixel y of target center
  double vision_confidence_ = 0.0;
  double vision_last_time_ = 0.0;
  bool   vision_target_valid_ = false;

  // Vision LOS rate tracking (for PN)
  double prev_los_az_ = 0.0;                // previous LOS azimuth [rad]
  double prev_los_el_ = 0.0;                // previous LOS elevation [rad]
  double prev_vision_time_ = 0.0;
  bool   los_rate_initialized_ = false;

  // --- Radar target ---
  Eigen::Vector3d radar_pos_{0, 0, 0};      // latest radar position (NED)
  double radar_last_time_ = 0.0;
  bool   radar_target_valid_ = false;

  // Radar linear predictor (needs 2 samples)
  Eigen::Vector3d radar_pos_prev_{0, 0, 0};
  double radar_time_prev_ = 0.0;
  bool   radar_predictor_ready_ = false;

  // Radar LOS rate tracking (for PN during RADAR_INTERCEPT)
  Eigen::Vector3d prev_radar_los_{1, 0, 0};
  double prev_radar_time_ = 0.0;
  bool   radar_los_initialized_ = false;

  // --- Orbit state ---
  double orbit_phase_ = 0.0;                // current angular position [rad]
  bool   orbit_center_set_ = false;

  // ═══════════════════════════════════════════════════════════════════════════
  //  Constants
  // ═══════════════════════════════════════════════════════════════════════════
  static constexpr double kGravity = 9.80665;          // m/s²
  static constexpr double kDeg2Rad = M_PI / 180.0;
  static constexpr double kRad2Deg = 180.0 / M_PI;
  static constexpr double kControlHz = 50.0;
  static constexpr double kControlDt = 1.0 / kControlHz;
  static constexpr double kPitchLevelRad = 0.0;        // level flight pitch
  static constexpr double kMinClosingVel = 1.0;        // prevent div-by-zero
};

}  // namespace interceptor_control

#endif  // INTERCEPTOR_CONTROL__INTERCEPTOR_CONTROL_NODE_HPP_
