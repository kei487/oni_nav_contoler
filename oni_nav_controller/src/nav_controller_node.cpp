#include "oni_nav_controller/nav_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/time.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

namespace oni_nav_controller
{

namespace
{

constexpr double kSearchOdomTimeoutMs = 500.0;

const std::vector<std::string> kLidarSelfFilterParameters{
  "lidar_self_filter_radius",
  "lidar_self_filter_min_z",
  "lidar_self_filter_max_z",
  "lidar_self_filter_prisms",
  "lidar_self_filter_boxes",
};

bool is_lidar_self_filter_parameter(const std::string & name)
{
  return std::find(kLidarSelfFilterParameters.begin(), kLidarSelfFilterParameters.end(), name) !=
         kLidarSelfFilterParameters.end();
}

struct ParsedSystemStateMode
{
  bool pinned{false};
  bool valid{true};
  uint8_t state{oni_msgs::msg::SystemState::IDLE};
};

ParsedSystemStateMode parse_system_state_mode(const std::string & mode)
{
  ParsedSystemStateMode parsed;
  if (mode.empty() || mode == "auto") {
    return parsed;
  }

  parsed.pinned = true;
  if (mode == "idle") {
    parsed.state = oni_msgs::msg::SystemState::IDLE;
  } else if (mode == "chase") {
    parsed.state = oni_msgs::msg::SystemState::CHASE;
  } else if (mode == "lost") {
    parsed.state = oni_msgs::msg::SystemState::LOST;
  } else if (mode == "stop") {
    parsed.state = oni_msgs::msg::SystemState::STOP;
  } else {
    parsed.valid = false;
  }
  return parsed;
}

}  // namespace

NavControllerNode::NavControllerNode(const rclcpp::NodeOptions & options)
: Node("nav_controller_node", options)
{
  control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);
  bbox_topic_ = declare_parameter<std::string>("bbox_topic", "/perception/bbox");
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/livox/imu");
  lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/livox/lidar");
  const auto lidar_obstacles_topic = declare_parameter<std::string>(
    "lidar_obstacles_topic", "/nav/lidar_obstacles");
  const auto lidar_filter_markers_topic = declare_parameter<std::string>(
    "lidar_self_filter_markers_topic", "/nav/lidar_self_filter_markers");
  odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
  system_state_topic_ = declare_parameter<std::string>("system_state_topic", "/system/state");
  use_external_system_state_ = declare_parameter<bool>("use_external_system_state", false);
  const auto system_state_mode = declare_parameter<std::string>("system_state_mode", "auto");
  if (!use_external_system_state_) {
    const auto parsed = parse_system_state_mode(system_state_mode);
    if (!parsed.valid) {
      RCLCPP_ERROR(
        get_logger(),
        "Unknown system_state_mode '%s' (expected auto|idle|chase|lost|stop); holding IDLE",
        system_state_mode.c_str());
      system_state_pinned_ = true;
      system_state_ = oni_msgs::msg::SystemState::IDLE;
    } else if (parsed.pinned) {
      system_state_pinned_ = true;
      system_state_ = parsed.state;
    }
  }
  cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  cmd_vel_raw_topic_ = declare_parameter<std::string>("cmd_vel_raw_topic", "/nav/cmd_vel_raw");
  target_lost_topic_ = declare_parameter<std::string>("target_lost_topic", "/nav/target_lost");
  debug_topic_ = declare_parameter<std::string>("debug_topic", "/nav/debug");
  hand_topic_ = declare_parameter<std::string>("hand_topic", "/hand");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_optical_frame");

  StateEstimatorParams ekf_params;
  ekf_params.process_noise_pos = declare_parameter<double>("ekf_process_noise_pos", 0.01);
  ekf_params.process_noise_theta = declare_parameter<double>("ekf_process_noise_theta", 0.01);
  ekf_params.process_noise_vel = declare_parameter<double>("ekf_process_noise_vel", 0.1);
  ekf_params.process_noise_omega = declare_parameter<double>("ekf_process_noise_omega", 0.1);
  ekf_params.meas_noise_vel = declare_parameter<double>("ekf_meas_noise_vel", 0.05);
  ekf_params.meas_noise_omega = declare_parameter<double>("ekf_meas_noise_omega", 0.05);
  state_estimator_ = StateEstimator(ekf_params);

  TargetLocalizerParams target_params;
  target_params.h_thresh = declare_parameter<double>("h_thresh", 120.0);
  target_params.h_hysteresis = declare_parameter<double>("h_hysteresis", 15.0);
  target_params.K_calib = declare_parameter<double>("K_calib", 200.0);
  target_params.image_width = declare_parameter<double>("image_width", target_params.image_width);
  image_center_u_ = target_params.image_width * 0.5;
  target_params.image_height = declare_parameter<double>("image_height", target_params.image_height);
  target_params.camera_h_fov = declare_parameter<double>("camera_h_fov", 1.0471975511965976);
  target_params.camera_v_fov = declare_parameter<double>("camera_v_fov", 0.7853981633974483);
  target_params.lidar_stable_frames = declare_parameter<int>("lidar_stable_frames", 3);
  target_params.dbscan_eps = declare_parameter<double>("dbscan_eps", 0.15);
  target_params.dbscan_min_pts = declare_parameter<int>("dbscan_min_pts", 5);
  target_params.leg_cluster_min_height = declare_parameter<double>("leg_cluster_min_height", 0.05);
  target_params.leg_cluster_max_height = declare_parameter<double>("leg_cluster_max_height", 1.2);
  target_params.leg_cluster_max_width = declare_parameter<double>("leg_cluster_max_width", 0.8);
  target_params.phase_b_max_bearing_error =
    declare_parameter<double>("phase_b_max_bearing_error", 0.5235987755982988);

  FailsafeParams failsafe_params;
  failsafe_params.target_lost_timeout_ms = declare_parameter<double>("target_lost_timeout_ms", 300.0);
  failsafe_params.use_dead_reckon_on_occlusion =
    declare_parameter<bool>("use_dead_reckon_on_occlusion", true);
  target_localizer_ = TargetLocalizer(target_params, failsafe_params);
  bbox_timeout_ms_ = declare_parameter<double>("bbox_timeout_ms", 500.0);
  lidar_timeout_ms_ = declare_parameter<double>("lidar_timeout_ms", 500.0);
  const LidarSelfFilter filter_defaults;
  declare_parameter("lidar_self_filter_radius", filter_defaults.radius);
  declare_parameter("lidar_self_filter_min_z", filter_defaults.min_z);
  declare_parameter("lidar_self_filter_max_z", filter_defaults.max_z);
  declare_parameter("lidar_self_filter_prisms", std::vector<double>{});
  declare_parameter("lidar_self_filter_boxes", std::vector<double>{});
  const auto lidar_filter = load_lidar_self_filter();
  lidar_filter_param_callback_ = add_on_set_parameters_callback(
    std::bind(&NavControllerNode::validate_lidar_self_filter, this, std::placeholders::_1));
  hand_distance_m_ = declare_parameter<double>("hand_distance_m", 1.0);
  hand_pulse_ms_ = declare_parameter<double>("hand_pulse_ms", 500.0);

  MotionControllerParams motion_params;
  motion_params.decel_rate = declare_parameter<double>("decel_rate", 2.0);
  motion_params.omega_max = declare_parameter<double>("omega_max", motion_params.omega_max);
  motion_params.reacquire_pause_duration_s = declare_parameter<double>(
    "reacquire_pause_duration_s", motion_params.reacquire_pause_duration_s);
  motion_controller_ = MotionController(motion_params);

  VelocityGuardParams guard_params;
  guard_params.enabled = declare_parameter<bool>("guard_enabled", guard_params.enabled);
  guard_params.slow_radius =
    declare_parameter<double>("guard_slow_radius", guard_params.slow_radius);
  guard_params.stop_radius =
    declare_parameter<double>("guard_stop_radius", guard_params.stop_radius);
  guard_params.slow_speed = declare_parameter<double>("guard_slow_speed", guard_params.slow_speed);
  guard_params.slow_omega = declare_parameter<double>("guard_slow_omega", guard_params.slow_omega);
  guard_params.slow_hold_s =
    declare_parameter<double>("guard_slow_hold_s", guard_params.slow_hold_s);
  guard_params.brake_decel =
    declare_parameter<double>("guard_brake_decel", guard_params.brake_decel);
  guard_params.latency_s = declare_parameter<double>("guard_latency_s", guard_params.latency_s);
  guard_params.min_points = declare_parameter<int>("guard_min_points", guard_params.min_points);
  guard_params.min_height = declare_parameter<double>("guard_min_height", guard_params.min_height);
  guard_params.max_height = declare_parameter<double>("guard_max_height", guard_params.max_height);
  guard_params.min_range = declare_parameter<double>("guard_min_range", guard_params.min_range);
  if (guard_params.slow_radius < 0.0 || guard_params.stop_radius < 0.0 ||
    guard_params.slow_speed < 0.0 || guard_params.slow_omega < 0.0 ||
    guard_params.slow_hold_s < 0.0 || guard_params.brake_decel <= 0.0 ||
    guard_params.latency_s < 0.0 || guard_params.min_points < 1 ||
    guard_params.min_height > guard_params.max_height || guard_params.min_range < 0.0)
  {
    throw std::invalid_argument(
            "guard_* parameters: radii, speeds, hold and latency must be >= 0, "
            "guard_brake_decel > 0, guard_min_points >= 1, guard_min_height <= guard_max_height");
  }
  velocity_guard_ = VelocityGuard(guard_params);
  if (guard_params.enabled) {
    RCLCPP_INFO(
      get_logger(),
      "Velocity guard: obstacle within %.2f m -> max %.2f m/s, %.2f rad/s (held %.2f s); "
      "no velocity toward obstacles within %.2f m, braking %.1f m/s^2 after %.2f s; "
      "points z %.2f..%.2f m, >= %d per 10 deg sector",
      guard_params.slow_radius, guard_params.slow_speed, guard_params.slow_omega,
      guard_params.slow_hold_s, guard_params.stop_radius, guard_params.brake_decel,
      guard_params.latency_s, guard_params.min_height, guard_params.max_height,
      guard_params.min_points);
  } else {
    RCLCPP_WARN(
      get_logger(), "Velocity guard is OFF (guard_enabled: false): nothing stops contact");
  }

#if ONI_NAV_WITH_ACADOS
  NmpcParams nmpc_params;
  nmpc_params.horizon_N = declare_parameter<int>("horizon_N", 20);
  nmpc_params.dt = declare_parameter<double>("dt", 0.05);
  nmpc_params.v_max = declare_parameter<double>("v_max", 1.0);
  nmpc_params.omega_max = motion_params.omega_max;
  nmpc_params.a_max = declare_parameter<double>("a_max", 2.0);
  nmpc_params.alpha_max = declare_parameter<double>("alpha_max", 4.0);
  nmpc_params.d_safe = declare_parameter<double>("d_safe", 0.55);
  nmpc_params.obstacle_weight = declare_parameter<double>("obstacle_weight", 300.0);
  nmpc_params.heading_weight = declare_parameter<double>("heading_weight", 100.0);
  nmpc_params.obstacle_min_height = declare_parameter<double>("obstacle_min_height", 0.05);
  nmpc_params.obstacle_max_height = declare_parameter<double>("obstacle_max_height", 1.5);
  nmpc_params.obstacle_min_range = declare_parameter<double>("obstacle_min_range", 0.12);
  nmpc_params.obstacle_max_range = declare_parameter<double>("obstacle_max_range", 3.0);
  nmpc_params.target_exclude_radius = declare_parameter<double>("target_exclude_radius", 0.5);
  nmpc_enabled_ = nmpc_solver_.initialize(nmpc_params);
  if (!nmpc_enabled_) {
    RCLCPP_ERROR(
      get_logger(),
      "NMPC solver initialization failed: v_max=%.2f omega_max=%.2f a_max=%.2f alpha_max=%.2f "
      "must be > 0, d_safe=%.2f obstacle_weight=%.2f heading_weight=%.2f must be >= 0",
      nmpc_params.v_max, nmpc_params.omega_max, nmpc_params.a_max, nmpc_params.alpha_max,
      nmpc_params.d_safe, nmpc_params.obstacle_weight, nmpc_params.heading_weight);
  } else {
    RCLCPP_INFO(
      get_logger(),
      "NMPC limits: v_max=%.2f m/s, omega_max=%.2f rad/s, a_max=%.2f m/s^2 per axis, "
      "alpha_max=%.2f rad/s^2, d_safe=%.2f m, obstacle_weight=%.1f, heading_weight=%.1f",
      nmpc_params.v_max, nmpc_params.omega_max, nmpc_params.a_max, nmpc_params.alpha_max,
      nmpc_params.d_safe, nmpc_params.obstacle_weight, nmpc_params.heading_weight);
    if (nmpc_params.horizon_N != nmpc_solver_.horizon_steps() ||
      std::abs(nmpc_params.dt - nmpc_solver_.step_time()) > 1e-9)
    {
      RCLCPP_WARN(
        get_logger(),
        "horizon_N/dt are fixed when the solver is generated (N=%d, dt=%.3f); "
        "the parameter values (N=%d, dt=%.3f) are ignored",
        nmpc_solver_.horizon_steps(), nmpc_solver_.step_time(),
        nmpc_params.horizon_N, nmpc_params.dt);
    }
  }
#else
  RCLCPP_WARN(
    get_logger(),
    "Built without Acados: NMPC disabled, cmd_vel stays zero while chasing. "
    "Install deps/acados_install and rebuild.");
#endif

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  bbox_sub_ = create_subscription<oni_msgs::msg::BBox>(
    bbox_topic_, rclcpp::SensorDataQoS(),
    std::bind(&NavControllerNode::on_bbox, this, std::placeholders::_1));

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, rclcpp::SensorDataQoS(),
    std::bind(&NavControllerNode::on_imu, this, std::placeholders::_1));

  lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_topic_, rclcpp::SensorDataQoS(),
    std::bind(&NavControllerNode::on_point_cloud, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::SensorDataQoS(),
    std::bind(&NavControllerNode::on_odom, this, std::placeholders::_1));

  if (use_external_system_state_) {
    system_state_sub_ = create_subscription<oni_msgs::msg::SystemState>(
      system_state_topic_, rclcpp::QoS(10),
      std::bind(&NavControllerNode::on_system_state, this, std::placeholders::_1));
  } else {
    system_state_pub_ = create_publisher<oni_msgs::msg::SystemState>(
      system_state_topic_, rclcpp::QoS(10));
    publish_system_state();
  }

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
  cmd_vel_raw_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_raw_topic_, 10);
  if (std::string(cmd_vel_raw_pub_->get_topic_name()) == cmd_vel_pub_->get_topic_name()) {
    throw std::invalid_argument("cmd_vel_raw_topic must differ from cmd_vel_topic");
  }
  target_lost_pub_ = create_publisher<std_msgs::msg::Bool>(target_lost_topic_, 10);
  hand_pub_ = create_publisher<std_msgs::msg::Bool>(hand_topic_, 10);
  debug_pub_ = create_publisher<oni_msgs::msg::NavDebug>(debug_topic_, 10);
  lidar_obstacles_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    lidar_obstacles_topic, rclcpp::SensorDataQoS());
  if (std::string(lidar_obstacles_pub_->get_topic_name()) == lidar_sub_->get_topic_name()) {
    throw std::invalid_argument("lidar_obstacles_topic must differ from the LiDAR input");
  }
  lidar_filter_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    lidar_filter_markers_topic, rclcpp::QoS(1).transient_local());
  parameter_event_sub_ = create_subscription<rcl_interfaces::msg::ParameterEvent>(
    "/parameter_events", rclcpp::ParameterEventsQoS(),
    std::bind(&NavControllerNode::on_parameter_event, this, std::placeholders::_1));
  publish_lidar_self_filter_markers(lidar_filter);
  publish_hand(false);

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&NavControllerNode::control_loop, this));

  last_control_time_ = now();

  std::string state_source;
  if (use_external_system_state_) {
    state_source = "external subscription on " + system_state_topic_;
  } else if (system_state_pinned_) {
    state_source = std::string("pinned ") + SystemStateMachine::name(system_state_) +
      ", publishing " + system_state_topic_;
  } else {
    state_source = "auto, publishing " + system_state_topic_;
  }

  RCLCPP_INFO(
    get_logger(),
    "NavControllerNode started at %.1f Hz (NMPC %s, cmd_vel: %s, odom: %s, lidar: %s, "
    "system_state: %s)",
    control_rate_hz_, nmpc_enabled_ ? "enabled" : "DISABLED", cmd_vel_topic_.c_str(),
    odom_topic_.c_str(), lidar_topic_.c_str(), state_source.c_str());
}

void NavControllerNode::on_bbox(const oni_msgs::msg::BBox::SharedPtr msg)
{
  if (!msg->lost && msg->h > 0.0 && std::isfinite(msg->u)) {
    target_was_on_right_ = msg->u > image_center_u_;
  }
  latest_bbox_ = msg;
  last_bbox_time_ = now();
  has_bbox_ = true;
}

void NavControllerNode::on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  latest_imu_ = msg;
  has_imu_ = true;
}

void NavControllerNode::on_point_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  last_lidar_time_ = now();
  has_lidar_ = true;

  auto points = extract_lidar_points_base(*msg);
  if (!points) {
    latest_lidar_points_.clear();
    return;
  }

  publish_lidar_obstacles(msg->header.stamp, *points);
  latest_lidar_points_ = std::move(*points);
}

void NavControllerNode::on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_odom_ = msg;
  last_odom_time_ = now();
  has_odom_ = true;

  if (!state_estimator_.is_initialized()) {
    initialize_state_from_odom(*msg);
  }
}

void NavControllerNode::on_system_state(const oni_msgs::msg::SystemState::SharedPtr msg)
{
  system_state_ = msg->state;
}

void NavControllerNode::control_loop()
{
  ++control_loop_count_;

  const rclcpp::Time current_time = now();
  double dt = (current_time - last_control_time_).seconds();
  last_control_time_ = current_time;

  if (dt <= 0.0 || dt > 1.0) {
    dt = 1.0 / control_rate_hz_;
  }

  if (state_estimator_.is_initialized()) {
    if (has_imu_ && latest_imu_) {
      state_estimator_.predict(dt, imu_from_msg(*latest_imu_));
    }

    if (has_odom_ && latest_odom_) {
      const auto vel = velocity_from_odom(*latest_odom_);

      tf2::Quaternion q;
      tf2::fromMsg(latest_odom_->pose.pose.orientation, q);
      double roll = 0.0;
      double pitch = 0.0;
      double yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

      state_estimator_.update_odom(
        vel,
        latest_odom_->pose.pose.position.x,
        latest_odom_->pose.pose.position.y,
        yaw);
    }
  } else if (has_odom_ && latest_odom_) {
    initialize_state_from_odom(*latest_odom_);
  }

  const auto age_ms = [&current_time](const rclcpp::Time & stamp) {
      return (current_time - stamp).seconds() * 1000.0;
    };

  const bool lidar_fresh = has_lidar_ && age_ms(last_lidar_time_) <= lidar_timeout_ms_;
  const std::vector<Eigen::Vector3d> no_lidar_points;
  const auto & lidar_points = lidar_fresh ? latest_lidar_points_ : no_lidar_points;
  if (has_lidar_ && !lidar_fresh) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "No LiDAR data for over %.0f ms: obstacle avoidance and Phase B are off",
      lidar_timeout_ms_);
  }

  // The detector publishes every frame (lost=true when it sees nothing), so
  // silence means it is down: both chasing and searching must stop.
  const bool bbox_fresh =
    has_bbox_ && latest_bbox_ && age_ms(last_bbox_time_) <= bbox_timeout_ms_;
  const bool perception_down = !bbox_fresh;

  if (has_bbox_) {
    BBoxInput bbox;
    bbox.lost = true;
    if (bbox_fresh) {
      bbox = bbox_from_msg(*latest_bbox_);
    }
    const CameraTransform camera_tf = lookup_camera_transform();
    target_localizer_.update(bbox, lidar_points, camera_tf, dt);

    if (target_localizer_.should_notify_lost()) {
      publish_target_lost(true);
      target_lost_latched_ = true;
      RCLCPP_WARN(get_logger(), "Target lost: publishing /nav/target_lost");
    } else if (target_lost_latched_ && target_localizer_.is_target_valid()) {
      publish_target_lost(false);
      target_lost_latched_ = false;
      RCLCPP_INFO(get_logger(), "Target reacquired: clearing /nav/target_lost");
    }
  }

  update_system_state(bbox_fresh);
  if (perception_down && system_state_ != oni_msgs::msg::SystemState::IDLE) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "No BBox on %s for over %.0f ms: stopping (is the detector running?)",
      bbox_topic_.c_str(), bbox_timeout_ms_);
  }

  std::optional<Velocity3> desired;
  double debug_cost = 0.0;

#if ONI_NAV_WITH_ACADOS
  const bool run_nmpc =
    !perception_down &&
    !target_localizer_.should_stop() &&
    system_state_ == oni_msgs::msg::SystemState::CHASE &&
    target_localizer_.is_target_valid() &&
    state_estimator_.is_initialized() &&
    nmpc_enabled_;
  if (!run_nmpc) {
    nmpc_solver_.reset_warm_start();
  } else {
    // p_target and LiDAR obstacles are in base_link, so NMPC is solved in that
    // frame: pose at the origin, body-frame velocities from the EKF.
    const auto x_world = state_estimator_.get_state();
    StateVector x_body = StateVector::Zero();
    x_body(VX) = x_world(VX);
    x_body(VY) = x_world(VY);
    x_body(OMEGA) = x_world(OMEGA);

    nmpc_solver_.set_target(target_localizer_.get_target());
    nmpc_solver_.set_obstacles(lidar_points);
    nmpc_solver_.set_initial_state(x_body);
    const bool solved = nmpc_solver_.solve();
    if (solved) {
      desired = nmpc_solver_.get_first_velocity();
      debug_cost = nmpc_solver_.last_cost();
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "NMPC solve failed (acados status %d): decelerating", nmpc_solver_.last_status());
    }
  }
#endif

  // Fully lost while CHASE is held from outside (pinned or external): start the
  // search pattern in this cycle. Auto mode already switches /system/state to LOST.
  uint8_t motion_state = system_state_;
  if (target_localizer_.should_stop() &&
    motion_state == oni_msgs::msg::SystemState::CHASE)
  {
    motion_state = oni_msgs::msg::SystemState::LOST;
  }

  std::optional<double> search_yaw;
  if (motion_state == oni_msgs::msg::SystemState::LOST && has_odom_ &&
    age_ms(last_odom_time_) <= kSearchOdomTimeoutMs)
  {
    const double yaw = state_estimator_.get_state()(THETA);
    if (std::isfinite(yaw)) {
      search_yaw = yaw;
    }
  }

  const auto cmd = motion_controller_.compute(
    desired,
    motion_state,
    perception_down,
    dt,
    target_was_on_right_,
    search_yaw);

  // Every self-filtered LiDAR point counts here, the target's included. With
  // stale LiDAR the list is empty and only the slow-mode hold still applies.
  const auto sent = velocity_guard_.apply(cmd, lidar_points, dt);
  if (velocity_guard_.status().limited) {
    motion_controller_.set_last_command(sent);
    log_velocity_guard(cmd, sent);
  }

  publish_cmd_vel_raw(cmd);
  publish_cmd_vel(sent.vx, sent.vy, sent.omega);
  publish_debug(debug_cost);
  update_hand_signal(
    target_localizer_.get_target(),
    system_state_ == oni_msgs::msg::SystemState::CHASE &&
    target_localizer_.is_target_valid(),
    dt);

  if (control_loop_count_ % static_cast<uint64_t>(control_rate_hz_) == 0) {
    const auto & x = state_estimator_.get_state();
    const auto target = target_localizer_.get_target();
    RCLCPP_DEBUG(
      get_logger(),
      "state=%s phase=%d target_valid=%d p=(%.2f, %.2f) ekf_vel=(%.2f, %.2f, %.2f)",
      SystemStateMachine::name(system_state_),
      static_cast<int>(target_localizer_.get_phase()),
      target_localizer_.is_target_valid(),
      target.x, target.y,
      x(VX), x(VY), x(OMEGA));
  }
}

void NavControllerNode::initialize_state_from_odom(const nav_msgs::msg::Odometry & odom)
{
  StateVector x0 = StateVector::Zero();
  x0(X) = odom.pose.pose.position.x;
  x0(Y) = odom.pose.pose.position.y;

  tf2::Quaternion q;
  tf2::fromMsg(odom.pose.pose.orientation, q);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  x0(THETA) = yaw;

  const auto vel = velocity_from_odom(odom);
  x0(VX) = vel.vx;
  x0(VY) = vel.vy;
  x0(OMEGA) = vel.omega;

  state_estimator_.reset(x0);
  RCLCPP_INFO(get_logger(), "StateEstimator initialized from odometry");
}

ImuSample NavControllerNode::imu_from_msg(const sensor_msgs::msg::Imu & imu) const
{
  ImuSample sample;
  sample.ax = imu.linear_acceleration.x;
  sample.ay = imu.linear_acceleration.y;
  sample.omega = imu.angular_velocity.z;
  return sample;
}

Velocity3 NavControllerNode::velocity_from_odom(const nav_msgs::msg::Odometry & odom) const
{
  Velocity3 vel;
  vel.vx = odom.twist.twist.linear.x;
  vel.vy = odom.twist.twist.linear.y;
  vel.omega = odom.twist.twist.angular.z;
  return vel;
}

BBoxInput NavControllerNode::bbox_from_msg(const oni_msgs::msg::BBox & bbox) const
{
  BBoxInput input;
  input.u = bbox.u;
  input.h = bbox.h;
  input.area_ratio = bbox.area_ratio;
  input.lost = bbox.lost;
  return input;
}

LidarSelfFilter NavControllerNode::load_lidar_self_filter(
  const std::vector<rclcpp::Parameter> & updates) const
{
  auto parameters = get_parameters(kLidarSelfFilterParameters);
  for (auto & parameter : parameters) {
    const auto update = std::find_if(
      updates.rbegin(), updates.rend(), [&parameter](const rclcpp::Parameter & value) {
        return value.get_name() == parameter.get_name();
      });
    if (update != updates.rend()) {
      parameter = *update;
    }
  }

  LidarSelfFilter filter{
    parameters[0].as_double(),
    parameters[1].as_double(),
    parameters[2].as_double(),
    LidarSelfFilter::parse_prisms(parameters[3].as_double_array()),
    LidarSelfFilter::parse_boxes(parameters[4].as_double_array()),
  };
  if (!filter.valid()) {
    throw std::invalid_argument(
      "LiDAR self-filter requires a finite, nonnegative radius and finite ordered z bounds");
  }
  return filter;
}

rcl_interfaces::msg::SetParametersResult NavControllerNode::validate_lidar_self_filter(
  const std::vector<rclcpp::Parameter> & updates) const
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const bool changes_filter = std::any_of(updates.begin(), updates.end(), [](const auto & update) {
    return is_lidar_self_filter_parameter(update.get_name());
  });
  if (changes_filter) {
    // The LiDAR callback reads the committed parameters after all callbacks accept them.
    try {
      load_lidar_self_filter(updates);
    } catch (const std::exception & error) {
      result.successful = false;
      result.reason = error.what();
    }
  }
  return result;
}

void NavControllerNode::on_parameter_event(const rcl_interfaces::msg::ParameterEvent & event)
{
  if (event.node == get_fully_qualified_name() && std::any_of(
      event.changed_parameters.begin(), event.changed_parameters.end(), [](const auto & parameter) {
        return is_lidar_self_filter_parameter(parameter.name);
      }))
  {
    publish_lidar_self_filter_markers(load_lidar_self_filter());
  }
}

void NavControllerNode::publish_lidar_self_filter_markers(const LidarSelfFilter & filter)
{
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray array;
  // Each message replaces the full display, including shapes removed from the parameters.
  auto & clear = array.markers.emplace_back();
  clear.header.frame_id = base_frame_;
  clear.action = Marker::DELETEALL;

  const auto add_marker = [this, &array](const char * ns, int32_t id, int32_t type) -> Marker & {
      auto & marker = array.markers.emplace_back();
      marker.header.frame_id = base_frame_;
      marker.ns = ns;
      marker.id = id;
      marker.type = type;
      marker.action = Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.frame_locked = true;
      return marker;
    };

  if (filter.radius > 0.0) {
    auto & cylinder = add_marker("cylinder", 0, Marker::CYLINDER);
    const double height = filter.max_z - filter.min_z;
    cylinder.pose.position.z = filter.min_z + height / 2.0;
    cylinder.scale.x = cylinder.scale.y = 2.0 * filter.radius;
    // A zero-height filter still excludes points on its plane. Show it as a thin disk.
    cylinder.scale.z = height > 0.0 ? height : 0.001;
    cylinder.color.b = 1.0f;
    cylinder.color.a = 0.3f;
  }

  for (size_t i = 0; i < filter.prisms.size(); ++i) {
    const auto & prism = filter.prisms[i];
    auto & marker = add_marker("prisms", static_cast<int32_t>(i), Marker::LINE_LIST);
    marker.scale.x = 0.01;
    marker.color.r = 1.0f;
    marker.color.g = 0.7f;
    marker.color.a = 1.0f;
    const auto corner = [](const Eigen::Vector2d & xy, double z) {
        geometry_msgs::msg::Point point;
        point.x = xy.x();
        point.y = xy.y();
        point.z = z;
        return point;
      };
    marker.points.reserve(6 * prism.base.size());
    for (size_t j = 0; j < prism.base.size(); ++j) {
      const auto & a = prism.base[j];
      const auto & b = prism.base[(j + 1) % prism.base.size()];
      const auto bottom = corner(a, 0.0);
      const auto top = corner(a, prism.height);
      marker.points.insert(marker.points.end(), {
        bottom, corner(b, 0.0), top, corner(b, prism.height), bottom, top});
    }
  }

  for (size_t i = 0; i < filter.boxes.size(); ++i) {
    const auto & box = filter.boxes[i];
    auto & marker = add_marker("boxes", static_cast<int32_t>(i), Marker::CUBE);
    const Eigen::Vector3d size = box.max - box.min;
    const Eigen::Vector3d center = box.min + size / 2.0;
    marker.pose.position.x = center.x();
    marker.pose.position.y = center.y();
    marker.pose.position.z = center.z();
    marker.scale.x = size.x();
    marker.scale.y = size.y();
    marker.scale.z = size.z();
    marker.color.g = 1.0f;
    marker.color.a = 0.3f;
  }

  lidar_filter_markers_pub_->publish(array);
}

std::optional<std::vector<Eigen::Vector3d>> NavControllerNode::extract_lidar_points_base(
  const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::vector<Eigen::Vector3d> points;
  if (cloud.width == 0 || cloud.height == 0) {
    return points;
  }

  Eigen::Isometry3d source_to_base = Eigen::Isometry3d::Identity();
  try {
    const auto tf_msg = tf_buffer_->lookupTransform(
      base_frame_, cloud.header.frame_id, cloud.header.stamp, tf2::durationFromSec(0.1));
    tf2::Transform tf_transform;
    tf2::fromMsg(tf_msg.transform, tf_transform);
    const tf2::Matrix3x3 basis = tf_transform.getBasis();
    Eigen::Matrix3d rotation;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        rotation(row, col) = basis[row][col];
      }
    }
    const tf2::Vector3 origin = tf_transform.getOrigin();
    source_to_base.linear() = rotation;
    source_to_base.translation() = Eigen::Vector3d(origin.x(), origin.y(), origin.z());
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "LiDAR TF lookup failed: %s", ex.what());
    return std::nullopt;
  }

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

  const auto filter = load_lidar_self_filter();
  points.reserve(cloud.width * cloud.height);
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    const auto point_base = filter.point_in_base(
      Eigen::Vector3d(*iter_x, *iter_y, *iter_z), source_to_base);
    if (point_base) {
      points.push_back(*point_base);
    }
  }

  return points;
}

void NavControllerNode::publish_lidar_obstacles(
  const builtin_interfaces::msg::Time & stamp, const std::vector<Eigen::Vector3d> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = base_frame_;
  cloud.height = 1;
  cloud.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  if (!points.empty()) {
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto & point : points) {
      *x = static_cast<float>(point.x());
      *y = static_cast<float>(point.y());
      *z = static_cast<float>(point.z());
      ++x;
      ++y;
      ++z;
    }
  }
  lidar_obstacles_pub_->publish(cloud);
}

CameraTransform NavControllerNode::lookup_camera_transform()
{
  CameraTransform camera_tf;
  try {
    const auto tf_msg = tf_buffer_->lookupTransform(
      camera_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));
    tf2::Transform tf_transform;
    tf2::fromMsg(tf_msg.transform, tf_transform);
    const tf2::Matrix3x3 basis = tf_transform.getBasis();
    Eigen::Matrix3d rotation;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        rotation(row, col) = basis[row][col];
      }
    }
    const tf2::Vector3 origin = tf_transform.getOrigin();
    camera_tf.base_to_camera.setIdentity();
    camera_tf.base_to_camera.linear() = rotation;
    camera_tf.base_to_camera.translation() = Eigen::Vector3d(origin.x(), origin.y(), origin.z());
    camera_tf.valid = true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Camera TF lookup failed (Phase B disabled): %s", ex.what());
  }
  return camera_tf;
}

void NavControllerNode::publish_cmd_vel(double vx, double vy, double omega)
{
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = vx;
  cmd.linear.y = vy;
  cmd.angular.z = omega;
  cmd_vel_pub_->publish(cmd);
}

void NavControllerNode::publish_cmd_vel_raw(const Velocity3 & cmd)
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x = cmd.vx;
  msg.linear.y = cmd.vy;
  msg.angular.z = cmd.omega;
  cmd_vel_raw_pub_->publish(msg);
}

void NavControllerNode::log_velocity_guard(const Velocity3 & raw, const Velocity3 & sent)
{
  const auto & status = velocity_guard_.status();
  if (status.obstacle) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Velocity guard%s: obstacle %.2f m at %+.0f deg, cmd (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)",
      status.slow ? " (slow mode)" : "", status.nearest_distance,
      status.nearest_bearing * 180.0 / M_PI, raw.vx, raw.vy, raw.omega,
      sent.vx, sent.vy, sent.omega);
  } else {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Velocity guard (slow mode hold): cmd (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)",
      raw.vx, raw.vy, raw.omega, sent.vx, sent.vy, sent.omega);
  }
}

void NavControllerNode::publish_hand(bool active)
{
  std_msgs::msg::Bool msg;
  msg.data = active;
  hand_pub_->publish(msg);
}

void NavControllerNode::update_hand_signal(
  const Target2D & target, bool chasing, double dt)
{
  const double distance =
    (target.valid) ? std::hypot(target.x, target.y) : std::numeric_limits<double>::infinity();
  const double release_distance = hand_distance_m_ * 1.1;

  if (hand_armed_ && chasing && distance <= hand_distance_m_) {
    hand_armed_ = false;
    hand_true_remaining_s_ = hand_pulse_ms_ * 1e-3;
    publish_hand(true);
    RCLCPP_INFO(
      get_logger(),
      "Hand pulse: target at %.2f m (<= %.2f m)", distance, hand_distance_m_);
  }

  if (hand_true_remaining_s_ > 0.0) {
    hand_true_remaining_s_ -= std::max(0.0, dt);
    if (hand_true_remaining_s_ <= 0.0) {
      hand_true_remaining_s_ = 0.0;
      publish_hand(false);
    }
  }

  // Re-arm only after the pulse ends and the target moves away (or is lost).
  if (!hand_armed_ && hand_true_remaining_s_ <= 0.0 &&
    (!target.valid || distance > release_distance))
  {
    hand_armed_ = true;
  }
}

void NavControllerNode::update_system_state(bool bbox_fresh)
{
  if (use_external_system_state_) {
    return;
  }

  if (!system_state_pinned_) {
    SystemStateMachine::Input input;
    input.bbox_fresh = bbox_fresh;
    if (bbox_fresh && latest_bbox_) {
      input.tracking = !latest_bbox_->lost && latest_bbox_->h > 0.0;
      input.tracker_idle = latest_bbox_->h <= 0.0;
    }
    input.fully_lost = has_bbox_ && target_localizer_.should_stop();

    const uint8_t next = system_state_machine_.update(input);
    if (next != system_state_) {
      RCLCPP_INFO(
        get_logger(), "System state %s -> %s",
        SystemStateMachine::name(system_state_), SystemStateMachine::name(next));
      system_state_ = next;
    }
  }

  publish_system_state();
}

void NavControllerNode::publish_system_state()
{
  if (!system_state_pub_) {
    return;
  }

  oni_msgs::msg::SystemState msg;
  msg.stamp = now();
  msg.state = system_state_;
  system_state_pub_->publish(msg);
}

void NavControllerNode::publish_target_lost(bool lost)
{
  std_msgs::msg::Bool msg;
  msg.data = lost;
  target_lost_pub_->publish(msg);
}

void NavControllerNode::publish_debug(double cost)
{
  oni_msgs::msg::NavDebug debug;
  debug.stamp = now();
  debug.phase = (target_localizer_.get_phase() == TargetPhase::B) ?
    oni_msgs::msg::NavDebug::PHASE_B :
    oni_msgs::msg::NavDebug::PHASE_A;

  const auto target = target_localizer_.get_target();
  debug.p_target = {target.x, target.y};

  if (state_estimator_.is_initialized()) {
    const auto & x = state_estimator_.get_state();
    debug.x_est = {x(X), x(Y), x(THETA), x(VX), x(VY), x(OMEGA)};
  } else {
    debug.x_est = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  }

  debug.cost = cost;
  debug.nav_status = static_cast<uint8_t>(motion_controller_.status());
  debug_pub_->publish(debug);
}

}  // namespace oni_nav_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<oni_nav_controller::NavControllerNode>());
  rclcpp::shutdown();
  return 0;
}
