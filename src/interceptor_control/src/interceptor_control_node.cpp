#include "interceptor_control/interceptor_control_node.hpp"

#include <cmath>
#include <algorithm>
#include <functional>

namespace interceptor_control
{

// ═══════════════════════════════════════════════════════════════════════════════
//  Constructor
// ═══════════════════════════════════════════════════════════════════════════════
InterceptorControlNode::InterceptorControlNode(const rclcpp::NodeOptions & options)
: Node("interceptor_control_node", options)
{
  // ── Declare parameters ─────────────────────────────────────────────────────
  this->declare_parameter<double>("pn_constant", 3.0);
  this->declare_parameter<double>("max_roll_deg", 60.0);
  this->declare_parameter<double>("vision_timeout_s", 2.0);
  this->declare_parameter<double>("radar_timeout_s", 8.0);

  this->declare_parameter<double>("orbit_radius_m", 100.0);
  this->declare_parameter<double>("orbit_altitude_m", 50.0);
  this->declare_parameter<double>("orbit_speed_mps", 15.0);

  this->declare_parameter<double>("cruise_thrust", 0.5);
  this->declare_parameter<double>("bank_compensation_gain", 0.15);

  this->declare_parameter<double>("high_speed_mps", 20.0);
  this->declare_parameter<double>("match_speed_mps", 12.0);
  this->declare_parameter<double>("speed_transition_dist_m", 500.0);
  this->declare_parameter<double>("speed_match_dist_m", 100.0);

  this->declare_parameter<int>("image_width", 640);
  this->declare_parameter<int>("image_height", 480);
  this->declare_parameter<double>("camera_hfov_rad", 1.396);

  this->declare_parameter<std::string>("vehicle_namespace", "/px4_1");

  // ── Read parameters ────────────────────────────────────────────────────────
  pn_constant_             = this->get_parameter("pn_constant").as_double();
  max_roll_rad_            = this->get_parameter("max_roll_deg").as_double() * kDeg2Rad;
  vision_timeout_s_        = this->get_parameter("vision_timeout_s").as_double();
  radar_timeout_s_         = this->get_parameter("radar_timeout_s").as_double();

  orbit_radius_m_          = this->get_parameter("orbit_radius_m").as_double();
  orbit_altitude_m_        = this->get_parameter("orbit_altitude_m").as_double();
  orbit_speed_mps_         = this->get_parameter("orbit_speed_mps").as_double();

  cruise_thrust_           = this->get_parameter("cruise_thrust").as_double();
  bank_compensation_gain_  = this->get_parameter("bank_compensation_gain").as_double();

  high_speed_mps_          = this->get_parameter("high_speed_mps").as_double();
  match_speed_mps_         = this->get_parameter("match_speed_mps").as_double();
  speed_transition_dist_m_ = this->get_parameter("speed_transition_dist_m").as_double();
  speed_match_dist_m_      = this->get_parameter("speed_match_dist_m").as_double();

  image_width_             = this->get_parameter("image_width").as_int();
  image_height_            = this->get_parameter("image_height").as_int();
  camera_hfov_rad_         = this->get_parameter("camera_hfov_rad").as_double();

  vehicle_namespace_       = this->get_parameter("vehicle_namespace").as_string();

  // ── Orbit centre (will be set on first odometry) ───────────────────────────
  orbit_center_ = Eigen::Vector3d(0, 0, -orbit_altitude_m_);  // NED: Z is down

  // ── QoS — PX4 uORB topics use BEST_EFFORT ─────────────────────────────────
  auto qos_px4 = rclcpp::QoS(10)
    .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
    .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
    .history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);

  auto qos_reliable = rclcpp::QoS(10).reliable();

  // ── Publishers ─────────────────────────────────────────────────────────────
  offboard_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
    vehicle_namespace_ + "/fmu/in/offboard_control_mode", 10);

  attitude_sp_pub_ = this->create_publisher<px4_msgs::msg::VehicleAttitudeSetpoint>(
    vehicle_namespace_ + "/fmu/in/vehicle_attitude_setpoint", 10);

  vehicle_cmd_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
    vehicle_namespace_ + "/fmu/in/vehicle_command", 10);

  // ── Subscribers ────────────────────────────────────────────────────────────
  odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
    vehicle_namespace_ + "/fmu/out/vehicle_odometry", qos_px4,
    std::bind(&InterceptorControlNode::odometry_callback, this, std::placeholders::_1));

  status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
    vehicle_namespace_ + "/fmu/out/vehicle_status", qos_px4,
    std::bind(&InterceptorControlNode::status_callback, this, std::placeholders::_1));

  // Vision target from interceptor_vision node (PointStamped: x=u, y=v, z=confidence)
  vision_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/interceptor/target", qos_reliable,
    std::bind(&InterceptorControlNode::vision_callback, this, std::placeholders::_1));

  // Radar target (PointStamped: x, y, z in NED frame) — arrives at ~1 Hz
  radar_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/radar/target_pos", qos_reliable,
    std::bind(&InterceptorControlNode::radar_callback, this, std::placeholders::_1));

  // ── Control loop timer (50 Hz) ─────────────────────────────────────────────
  control_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / kControlHz)),
    std::bind(&InterceptorControlNode::control_loop, this));

  RCLCPP_INFO(this->get_logger(),
    "InterceptorControlNode started — PN constant: %.1f, max roll: %.0f°",
    pn_constant_, max_roll_rad_ * kRad2Deg);
  RCLCPP_INFO(this->get_logger(), "Vehicle namespace: %s", vehicle_namespace_.c_str());
  RCLCPP_INFO(this->get_logger(), "FSM State: ORBIT_PATROL (waiting for targets)");
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Main Control Loop (50 Hz)
// ═══════════════════════════════════════════════════════════════════════════════
void InterceptorControlNode::control_loop()
{
  // Always publish offboard heartbeat — PX4 requires continuous stream
  publish_offboard_control_mode();

  // Wait for first odometry before doing anything
  if (!odom_received_) {
    return;
  }

  // ── Arm & switch to offboard after enough setpoints ───────────────────────
  if (offboard_setpoint_counter_ < 20) {
    offboard_setpoint_counter_++;

    // Publish a neutral attitude to build up the setpoint stream
    publish_attitude_setpoint(0.0, kPitchLevelRad, current_yaw_, cruise_thrust_);

    if (offboard_setpoint_counter_ == 15) {
      // Switch to offboard mode
      publish_vehicle_command(
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
        1.0f, 6.0f);  // base_mode=1, custom_mode=6 (OFFBOARD)
      RCLCPP_INFO(this->get_logger(), "Requesting OFFBOARD mode...");
    }

    if (offboard_setpoint_counter_ == 20) {
      // Arm the vehicle
      publish_vehicle_command(
        px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
        1.0f);
      RCLCPP_INFO(this->get_logger(), "Arming vehicle...");
    }
    return;
  }

  // ── Update FSM transitions ────────────────────────────────────────────────
  update_fsm();

  // ── Execute current state ─────────────────────────────────────────────────
  switch (current_state_) {
    case State::ORBIT_PATROL:
      execute_orbit_patrol();
      break;
    case State::RADAR_INTERCEPT:
      execute_radar_intercept();
      break;
    case State::VISUAL_INTERCEPT:
      execute_visual_intercept();
      break;
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  FSM Transition Logic
// ═══════════════════════════════════════════════════════════════════════════════
void InterceptorControlNode::update_fsm()
{
  const double t = now_sec();

  // ── Update sensor validity ────────────────────────────────────────────────
  vision_target_valid_ = (vision_confidence_ > 0.1) &&
                          ((t - vision_last_time_) < vision_timeout_s_);
  radar_target_valid_  = (radar_last_time_ > 0.0) &&
                          ((t - radar_last_time_) < radar_timeout_s_);

  State prev_state = current_state_;

  switch (current_state_) {
    // ── ORBIT_PATROL ──────────────────────────────────────────────────────
    case State::ORBIT_PATROL:
      if (vision_target_valid_) {
        current_state_ = State::VISUAL_INTERCEPT;
      } else if (radar_target_valid_) {
        current_state_ = State::RADAR_INTERCEPT;
      }
      break;

    // ── RADAR_INTERCEPT ───────────────────────────────────────────────────
    case State::RADAR_INTERCEPT:
      if (vision_target_valid_) {
        // Upgrade to visual guidance (higher precision terminal phase)
        current_state_ = State::VISUAL_INTERCEPT;
      } else if (!radar_target_valid_) {
        // Radar lost → fall back to patrol
        current_state_ = State::ORBIT_PATROL;
      }
      break;

    // ── VISUAL_INTERCEPT ──────────────────────────────────────────────────
    case State::VISUAL_INTERCEPT:
      if (!vision_target_valid_) {
        if (radar_target_valid_) {
          // Vision lost but radar still available → downgrade
          current_state_ = State::RADAR_INTERCEPT;
        } else {
          // Both lost → return to patrol
          current_state_ = State::ORBIT_PATROL;
        }
      }
      break;
  }

  // ── Log state transitions ─────────────────────────────────────────────────
  if (current_state_ != prev_state) {
    const char * state_names[] = {"ORBIT_PATROL", "RADAR_INTERCEPT", "VISUAL_INTERCEPT"};
    RCLCPP_WARN(this->get_logger(), "FSM Transition: %s → %s",
      state_names[static_cast<int>(prev_state)],
      state_names[static_cast<int>(current_state_)]);

    // Reset LOS rate tracking on state transitions to avoid stale data
    los_rate_initialized_ = false;
    radar_los_initialized_ = false;
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  State Executors
// ═══════════════════════════════════════════════════════════════════════════════

// ── ORBIT_PATROL ─────────────────────────────────────────────────────────────
// Fly a coordinated circle at constant altitude.
// We command a steady bank angle that produces the desired turn radius:
//   φ_orbit = atan(V² / (g · R))
// plus thrust to maintain altitude in the bank.
void InterceptorControlNode::execute_orbit_patrol()
{
  // Set orbit centre to current position on first call
  if (!orbit_center_set_) {
    orbit_center_ = Eigen::Vector3d(
      position_ned_.x(),
      position_ned_.y(),
      -orbit_altitude_m_);  // NED: negative Z = up
    orbit_center_set_ = true;
    RCLCPP_INFO(this->get_logger(),
      "Orbit centre set: N=%.1f, E=%.1f, D=%.1f",
      orbit_center_.x(), orbit_center_.y(), orbit_center_.z());
  }

  // Orbit bank angle:  φ = atan(V² / (g·R))
  const double v = std::max(orbit_speed_mps_, 5.0);
  const double orbit_roll = std::atan2(v * v, kGravity * orbit_radius_m_);

  // Desired yaw: tangent to the circle — advance phase by ω·dt
  // ω = V / R
  const double omega = v / orbit_radius_m_;
  orbit_phase_ += omega * kControlDt;
  if (orbit_phase_ > 2.0 * M_PI) orbit_phase_ -= 2.0 * M_PI;

  const double desired_yaw = orbit_phase_ + M_PI / 2.0;  // tangent direction

  // Altitude hold: simple proportional pitch correction
  const double alt_error = orbit_center_.z() - position_ned_.z();  // NED: error in -Z
  const double pitch_cmd = std::clamp(alt_error * 0.1, -15.0 * kDeg2Rad, 15.0 * kDeg2Rad);

  const double thrust = compute_thrust(orbit_roll);

  publish_attitude_setpoint(orbit_roll, pitch_cmd, desired_yaw, thrust);
}

// ── RADAR_INTERCEPT ──────────────────────────────────────────────────────────
// Chase the linearly-predicted target position.
// Uses PN guidance based on radar LOS rate when predictor is ready,
// otherwise uses simple proportional heading correction.
void InterceptorControlNode::execute_radar_intercept()
{
  // Predict where the target is NOW (between 4-second radar updates)
  Eigen::Vector3d target_est;
  if (radar_predictor_ready_) {
    target_est = predict_target_position();
  } else {
    target_est = radar_pos_;  // Only one sample — use raw position
  }

  // ── Distance to target → adaptive speed ───────────────────────────────────
  const Eigen::Vector3d los_vec = target_est - position_ned_;
  const double dist = los_vec.norm();
  const double v_ref = compute_reference_speed(dist);

  // ── Compute roll command ──────────────────────────────────────────────────
  double roll_cmd;
  if (radar_predictor_ready_) {
    // Use PN guidance from radar LOS
    roll_cmd = compute_pn_roll_from_radar();
  } else {
    // Simple proportional heading correction toward target
    const double target_bearing = std::atan2(los_vec.y(), los_vec.x());
    double heading_error = target_bearing - current_yaw_;
    // Wrap to [-π, π]
    while (heading_error > M_PI)  heading_error -= 2.0 * M_PI;
    while (heading_error < -M_PI) heading_error += 2.0 * M_PI;

    // Proportional roll: roll ∝ heading error
    roll_cmd = std::clamp(heading_error * 1.5, -max_roll_rad_, max_roll_rad_);
  }

  // Clamp roll
  roll_cmd = std::clamp(roll_cmd, -max_roll_rad_, max_roll_rad_);

  // ── Altitude hold toward target altitude ──────────────────────────────────
  const double alt_error = target_est.z() - position_ned_.z();
  const double pitch_cmd = std::clamp(alt_error * 0.1, -15.0 * kDeg2Rad, 15.0 * kDeg2Rad);

  // ── Yaw: point toward target ──────────────────────────────────────────────
  const double desired_yaw = std::atan2(los_vec.y(), los_vec.x());

  // ── Thrust with bank compensation ─────────────────────────────────────────
  const double thrust = compute_thrust(roll_cmd);

  publish_attitude_setpoint(roll_cmd, pitch_cmd, desired_yaw, thrust);

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
    "RADAR_INTERCEPT: dist=%.0fm, roll=%.1f°, thrust=%.2f, Vref=%.1f m/s",
    dist, roll_cmd * kRad2Deg, thrust, v_ref);
}

// ── VISUAL_INTERCEPT ─────────────────────────────────────────────────────────
// Terminal guidance using Pure Proportional Navigation from camera data.
// The camera pixel error gives the LOS angle; its rate gives λ̇.
void InterceptorControlNode::execute_visual_intercept()
{
  // ── PN roll from vision ───────────────────────────────────────────────────
  double roll_cmd = compute_pn_roll_from_vision();
  roll_cmd = std::clamp(roll_cmd, -max_roll_rad_, max_roll_rad_);

  // ── Estimate distance to target (if radar available, use it) ──────────────
  double dist_est = 500.0;  // default if no radar
  if (radar_target_valid_ && radar_predictor_ready_) {
    Eigen::Vector3d target_est = predict_target_position();
    dist_est = (target_est - position_ned_).norm();
  }
  (void)compute_reference_speed(dist_est);  // Speed ref used for future thrust scaling

  // ── Pitch: try to keep target centred vertically ──────────────────────────
  // Pixel v error → pitch correction
  const double v_center = image_height_ / 2.0;
  const double v_error_normalized = (vision_v_ - v_center) / (image_height_ / 2.0);
  // Positive v_error means target is below centre → pitch down (positive in NED)
  const double pitch_cmd = std::clamp(v_error_normalized * 10.0 * kDeg2Rad,
                                       -15.0 * kDeg2Rad, 15.0 * kDeg2Rad);

  // ── Yaw: current heading (PN handles lateral via roll) ────────────────────
  const double desired_yaw = current_yaw_;

  // ── Thrust with bank compensation ─────────────────────────────────────────
  const double thrust = compute_thrust(roll_cmd);

  publish_attitude_setpoint(roll_cmd, pitch_cmd, desired_yaw, thrust);

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
    "VISUAL_INTERCEPT: u=%.0f v=%.0f conf=%.2f roll=%.1f° thrust=%.2f",
    vision_u_, vision_v_, vision_confidence_, roll_cmd * kRad2Deg, thrust);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Proportional Navigation — Vision
// ═══════════════════════════════════════════════════════════════════════════════
//
//  Pure Proportional Navigation (PPN):
//    a_cmd = N · V_c · λ̇
//
//  Where:
//    N   = navigation constant (3.0 typical for head-on geometry)
//    V_c = closing velocity (how fast the gap shrinks)
//    λ̇  = rate of change of Line-of-Sight angle
//
//  From camera pixels to LOS angle:
//    θ_az = (u - u_center) / image_width · HFOV
//    The LOS rate λ̇ ≈ Δθ_az / Δt
//
//  From lateral acceleration to roll angle (coordinated turn):
//    φ = atan(a_cmd / g)
//
double InterceptorControlNode::compute_pn_roll_from_vision()
{
  const double t = now_sec();

  // ── Compute current LOS azimuth from pixel position ───────────────────────
  const double u_center = image_width_ / 2.0;
  const double v_center = image_height_ / 2.0;

  // Pixel offset → angular offset (small-angle projection)
  const double los_az = (vision_u_ - u_center) / image_width_ * camera_hfov_rad_;
  const double los_el = (vision_v_ - v_center) / image_height_ *
                         (camera_hfov_rad_ * image_height_ / image_width_);  // VFOV

  if (!los_rate_initialized_) {
    prev_los_az_ = los_az;
    prev_los_el_ = los_el;
    prev_vision_time_ = t;
    los_rate_initialized_ = true;
    return 0.0;  // No rate yet — hold wings level
  }

  // ── LOS rate (λ̇) ─────────────────────────────────────────────────────────
  const double dt = t - prev_vision_time_;
  if (dt < 1e-6) return 0.0;  // guard against zero dt

  const double los_rate_az = (los_az - prev_los_az_) / dt;

  // Update previous values
  prev_los_az_ = los_az;
  prev_los_el_ = los_el;
  prev_vision_time_ = t;

  // ── Closing velocity estimate ─────────────────────────────────────────────
  // Without range info from vision, use current airspeed as V_c approximation.
  // In a head-on scenario, V_c ≈ V_own + V_target; using V_own is conservative.
  const double v_closing = std::max(airspeed_, kMinClosingVel);

  // ── PPN command ───────────────────────────────────────────────────────────
  //   a_cmd = N · V_c · λ̇
  const double a_cmd = pn_constant_ * v_closing * los_rate_az;

  // ── Lateral acceleration → roll angle ─────────────────────────────────────
  //   In a coordinated turn: L·sin(φ) = m·a_cmd  and  L·cos(φ) = m·g
  //   ⇒ tan(φ) = a_cmd / g
  //   ⇒ φ = atan(a_cmd / g)
  const double roll_cmd = std::atan2(a_cmd, kGravity);

  return roll_cmd;
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Proportional Navigation — Radar
// ═══════════════════════════════════════════════════════════════════════════════
//
//  Same PPN law, but LOS is computed from 3D radar vectors:
//    LOS_vector = target_pos - own_pos
//    λ_az = atan2(LOS_y, LOS_x)
//    λ̇_az = Δλ_az / Δt
//
double InterceptorControlNode::compute_pn_roll_from_radar()
{
  const double t = now_sec();

  // Predicted target position
  const Eigen::Vector3d target_est = predict_target_position();
  const Eigen::Vector3d los_vec = target_est - position_ned_;

  // LOS azimuth in NED
  const double los_az = std::atan2(los_vec.y(), los_vec.x());

  if (!radar_los_initialized_) {
    prev_radar_los_ = los_vec.normalized();
    prev_radar_time_ = t;
    radar_los_initialized_ = true;

    // Fallback: simple proportional heading
    double heading_error = los_az - current_yaw_;
    while (heading_error > M_PI)  heading_error -= 2.0 * M_PI;
    while (heading_error < -M_PI) heading_error += 2.0 * M_PI;
    return std::clamp(heading_error * 1.5, -max_roll_rad_, max_roll_rad_);
  }

  const double dt = t - prev_radar_time_;
  if (dt < 1e-6) return 0.0;

  // Previous LOS azimuth
  const double prev_los_az = std::atan2(prev_radar_los_.y(), prev_radar_los_.x());

  // LOS rate
  double los_rate_az = (los_az - prev_los_az) / dt;
  // Handle wraparound
  if (los_rate_az > M_PI / dt)  los_rate_az -= 2.0 * M_PI / dt;
  if (los_rate_az < -M_PI / dt) los_rate_az += 2.0 * M_PI / dt;

  prev_radar_los_ = los_vec.normalized();
  prev_radar_time_ = t;

  // Closing velocity (approach speed toward target)
  const double range = los_vec.norm();
  const Eigen::Vector3d los_unit = los_vec / std::max(range, 0.1);
  const double v_closing = std::max(-velocity_ned_.dot(los_unit) + airspeed_, kMinClosingVel);
  // Note: negative dot product since we're moving toward the target

  // PPN: a_cmd = N · V_c · λ̇
  const double a_cmd = pn_constant_ * v_closing * los_rate_az;

  // Roll angle: φ = atan(a_cmd / g)
  const double roll_cmd = std::atan2(a_cmd, kGravity);

  return roll_cmd;
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Linear Predictor (Radar)
// ═══════════════════════════════════════════════════════════════════════════════
//
//  Radar arrives at ~1 Hz (every 1 second). Between updates we extrapolate:
//
//    vel_est = (pos_last − pos_prev) / (t_last − t_prev)
//    pos_predicted = pos_last + vel_est · (t_now − t_last)
//
//  This is a simple constant-velocity model. It degrades gracefully if the
//  target manoeuvres — the next radar update will correct the estimate.
//
Eigen::Vector3d InterceptorControlNode::predict_target_position()
{
  if (!radar_predictor_ready_) {
    return radar_pos_;  // Only one sample available
  }

  const double dt_samples = radar_last_time_ - radar_time_prev_;
  if (dt_samples < 1e-3) {
    return radar_pos_;
  }

  // Estimated target velocity
  const Eigen::Vector3d vel_est = (radar_pos_ - radar_pos_prev_) / dt_samples;

  // Extrapolate to current time
  const double dt_predict = now_sec() - radar_last_time_;

  // Limit prediction horizon to 2× update interval to prevent runaway
  const double dt_clamped = std::min(dt_predict, dt_samples * 2.0);

  return radar_pos_ + vel_est * dt_clamped;
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Adaptive Throttle — Bank-Angle Compensation
// ═══════════════════════════════════════════════════════════════════════════════
//
//  When the aircraft banks, two things happen:
//    1. The vertical component of lift decreases: L_vert = L · cos(φ)
//       → The aircraft sinks unless thrust is increased.
//    2. Induced drag increases proportionally to load factor: n = 1/cos(φ)
//       → More thrust is needed to maintain speed.
//
//  Compensation formula:
//    T_cmd = T_cruise + k_bank · (1/cos(φ) − 1)
//
//  At φ=0°:  factor = 0    → T_cmd = T_cruise  (no extra thrust)
//  At φ=45°: factor ≈ 0.41 → mild increase
//  At φ=60°: factor = 1.0  → significant increase
//
//  The gain k_bank controls how aggressively we compensate.
//
double InterceptorControlNode::compute_thrust(double roll_rad) const
{
  const double cos_roll = std::cos(std::abs(roll_rad));
  // Avoid division by zero at extreme bank angles
  const double load_factor = 1.0 / std::max(cos_roll, 0.2);
  const double bank_compensation = bank_compensation_gain_ * (load_factor - 1.0);

  double thrust = cruise_thrust_ + bank_compensation;

  // Clamp thrust to [0.1, 1.0] — never fully cut throttle in flight
  return std::clamp(thrust, 0.1, 1.0);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Adaptive Speed Management
// ═══════════════════════════════════════════════════════════════════════════════
double InterceptorControlNode::compute_reference_speed(double distance_to_target) const
{
  if (distance_to_target > speed_transition_dist_m_) {
    return high_speed_mps_;
  } else if (distance_to_target < speed_match_dist_m_) {
    return match_speed_mps_;
  } else {
    // Linear interpolation between match_speed and high_speed
    const double t = (distance_to_target - speed_match_dist_m_) /
                     (speed_transition_dist_m_ - speed_match_dist_m_);
    return match_speed_mps_ + t * (high_speed_mps_ - match_speed_mps_);
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Publishing Helpers
// ═══════════════════════════════════════════════════════════════════════════════

void InterceptorControlNode::publish_attitude_setpoint(
  double roll_rad, double pitch_rad, double yaw_rad, double thrust)
{
  px4_msgs::msg::VehicleAttitudeSetpoint msg;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

  // Convert Euler → quaternion (PX4 expects w, x, y, z)
  const Eigen::Quaterniond q = euler_to_quaternion(roll_rad, pitch_rad, yaw_rad);
  msg.q_d[0] = static_cast<float>(q.w());
  msg.q_d[1] = static_cast<float>(q.x());
  msg.q_d[2] = static_cast<float>(q.y());
  msg.q_d[3] = static_cast<float>(q.z());

  // Fixed-wing: thrust_body[0] = forward thrust (body X axis)
  // thrust_body[1] = 0 (lateral)
  // thrust_body[2] = 0 (vertical — not used for FW)
  msg.thrust_body[0] = static_cast<float>(thrust);
  msg.thrust_body[1] = 0.0f;
  msg.thrust_body[2] = 0.0f;

  attitude_sp_pub_->publish(msg);
}

void InterceptorControlNode::publish_offboard_control_mode()
{
  px4_msgs::msg::OffboardControlMode msg;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

  // We control via attitude setpoints
  msg.position       = false;
  msg.velocity       = false;
  msg.acceleration   = false;
  msg.attitude       = true;
  msg.body_rate      = false;
  msg.thrust_and_torque = false;
  msg.direct_actuator   = false;

  offboard_mode_pub_->publish(msg);
}

void InterceptorControlNode::publish_vehicle_command(
  uint16_t command, float param1, float param2)
{
  px4_msgs::msg::VehicleCommand msg;
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;

  vehicle_cmd_pub_->publish(msg);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Callbacks
// ═══════════════════════════════════════════════════════════════════════════════

void InterceptorControlNode::odometry_callback(
  const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
  // Position (NED frame)
  position_ned_.x() = msg->position[0];
  position_ned_.y() = msg->position[1];
  position_ned_.z() = msg->position[2];

  // Velocity (NED frame)
  velocity_ned_.x() = msg->velocity[0];
  velocity_ned_.y() = msg->velocity[1];
  velocity_ned_.z() = msg->velocity[2];

  // Attitude quaternion (w, x, y, z)
  attitude_q_.w() = msg->q[0];
  attitude_q_.x() = msg->q[1];
  attitude_q_.y() = msg->q[2];
  attitude_q_.z() = msg->q[3];

  // Extract yaw from quaternion (for heading calculations)
  // Yaw = atan2(2(qw·qz + qx·qy), 1 − 2(qy² + qz²))
  const double siny_cosp = 2.0 * (attitude_q_.w() * attitude_q_.z() +
                                    attitude_q_.x() * attitude_q_.y());
  const double cosy_cosp = 1.0 - 2.0 * (attitude_q_.y() * attitude_q_.y() +
                                          attitude_q_.z() * attitude_q_.z());
  current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

  // Airspeed (magnitude of velocity vector, approximate for simulation)
  airspeed_ = velocity_ned_.norm();

  odom_received_ = true;
}

void InterceptorControlNode::status_callback(
  const px4_msgs::msg::VehicleStatus::SharedPtr msg)
{
  nav_state_ = msg->nav_state;
  arming_state_ = msg->arming_state;
}

void InterceptorControlNode::vision_callback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  // Vision node publishes: x=u (pixel), y=v (pixel), z=confidence
  vision_u_ = msg->point.x;
  vision_v_ = msg->point.y;
  vision_confidence_ = msg->point.z;
  vision_last_time_ = now_sec();
}

void InterceptorControlNode::radar_callback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  const double t = now_sec();

  // Shift current → previous (for linear predictor)
  if (radar_last_time_ > 0.0) {
    radar_pos_prev_ = radar_pos_;
    radar_time_prev_ = radar_last_time_;
    radar_predictor_ready_ = true;
  }

  // Store new radar measurement (NED coordinates)
  radar_pos_.x() = msg->point.x;
  radar_pos_.y() = msg->point.y;
  radar_pos_.z() = msg->point.z;
  radar_last_time_ = t;

  RCLCPP_INFO(this->get_logger(),
    "Radar update: [%.1f, %.1f, %.1f] predictor=%s",
    radar_pos_.x(), radar_pos_.y(), radar_pos_.z(),
    radar_predictor_ready_ ? "READY" : "WAIT");
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Utility Functions
// ═══════════════════════════════════════════════════════════════════════════════

Eigen::Quaterniond InterceptorControlNode::euler_to_quaternion(
  double roll, double pitch, double yaw)
{
  // ZYX convention (yaw → pitch → roll) — standard aerospace
  // PX4 uses NED frame with FRD body frame
  Eigen::Quaterniond q =
    Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX());
  return q.normalized();
}

double InterceptorControlNode::now_sec()
{
  return this->get_clock()->now().seconds();
}

}  // namespace interceptor_control

// ── main ──────────────────────────────────────────────────────────────────────
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<interceptor_control::InterceptorControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
