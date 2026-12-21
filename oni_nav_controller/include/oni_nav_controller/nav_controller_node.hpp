#ifndef ONI_NAV_CONTROLLER__NAV_CONTROLLER_NODE_HPP_
#define ONI_NAV_CONTROLLER__NAV_CONTROLLER_NODE_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "oni_msgs/msg/b_box.hpp"
#include "oni_msgs/msg/nav_debug.hpp"
#include "oni_msgs/msg/system_state.hpp"
#include "oni_nav_controller/lidar_point_filter.hpp"
#include "oni_nav_controller/motion_controller.hpp"
#include "oni_nav_controller/state_estimator.hpp"
#include "oni_nav_controller/system_state_machine.hpp"
#include "oni_nav_controller/target_localizer.hpp"
#include "oni_nav_controller/types.hpp"
#include "oni_nav_controller/velocity_guard.hpp"
#if ONI_NAV_WITH_ACADOS
#include "oni_nav_controller/nmpc_solver.hpp"
#endif
#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace oni_nav_controller
{

class NavControllerNode : public rclcpp::Node
{
public:
  explicit NavControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_bbox(const oni_msgs::msg::BBox::SharedPtr msg);
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void on_point_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void on_system_state(const oni_msgs::msg::SystemState::SharedPtr msg);
  void control_loop();
  void publish_cmd_vel(double vx, double vy, double omega);
  void publish_cmd_vel_raw(const Velocity3 & cmd);
  void log_velocity_guard(const Velocity3 & raw, const Velocity3 & sent);
  void publish_debug(double cost = 0.0);
  void publish_system_state();
  void publish_target_lost(bool lost);
  void update_system_state(bool bbox_fresh);
  void publish_hand(bool active);
  void update_hand_signal(const Target2D & target, bool chasing, double dt);
  void initialize_state_from_odom(const nav_msgs::msg::Odometry & odom);
  ImuSample imu_from_msg(const sensor_msgs::msg::Imu & imu) const;
  Velocity3 velocity_from_odom(const nav_msgs::msg::Odometry & odom) const;
  BBoxInput bbox_from_msg(const oni_msgs::msg::BBox & bbox) const;
  LidarSelfFilter load_lidar_self_filter(
    const std::vector<rclcpp::Parameter> & updates = {}) const;
  rcl_interfaces::msg::SetParametersResult validate_lidar_self_filter(
    const std::vector<rclcpp::Parameter> & updates) const;
  void on_parameter_event(const rcl_interfaces::msg::ParameterEvent & event);
  void publish_lidar_self_filter_markers(const LidarSelfFilter & filter);
  std::optional<std::vector<Eigen::Vector3d>> extract_lidar_points_base(
    const sensor_msgs::msg::PointCloud2 & cloud);
  void publish_lidar_obstacles(
    const builtin_interfaces::msg::Time & stamp, const std::vector<Eigen::Vector3d> & points);
  CameraTransform lookup_camera_transform();

  // Parameters
  double control_rate_hz_{20.0};
  std::string bbox_topic_;
  std::string imu_topic_;
  std::string lidar_topic_;
  std::string odom_topic_;
  std::string system_state_topic_;
  std::string cmd_vel_topic_;
  std::string cmd_vel_raw_topic_;
  std::string target_lost_topic_;
  std::string debug_topic_;
  std::string hand_topic_;
  std::string base_frame_{"base_link"};
  std::string camera_frame_{"camera_optical_frame"};
  double bbox_timeout_ms_{500.0};
  double lidar_timeout_ms_{500.0};
  double image_center_u_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr lidar_filter_param_callback_;
  double hand_distance_m_{1.0};
  double hand_pulse_ms_{500.0};

  // Subscribers
  rclcpp::Subscription<oni_msgs::msg::BBox>::SharedPtr bbox_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<oni_msgs::msg::SystemState>::SharedPtr system_state_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr parameter_event_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_raw_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr target_lost_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hand_pub_;
  rclcpp::Publisher<oni_msgs::msg::NavDebug>::SharedPtr debug_pub_;
  rclcpp::Publisher<oni_msgs::msg::SystemState>::SharedPtr system_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_obstacles_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr lidar_filter_markers_pub_;
  bool hand_armed_{true};
  double hand_true_remaining_s_{0.0};

  // TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Timer
  rclcpp::TimerBase::SharedPtr control_timer_;

  bool has_bbox_{false};
  bool has_imu_{false};
  bool has_lidar_{false};
  bool has_odom_{false};
  bool target_was_on_right_{false};
  bool use_external_system_state_{false};
  bool system_state_pinned_{false};
  uint8_t system_state_{oni_msgs::msg::SystemState::IDLE};
  SystemStateMachine system_state_machine_;

  oni_msgs::msg::BBox::SharedPtr latest_bbox_;
  sensor_msgs::msg::Imu::SharedPtr latest_imu_;
  std::vector<Eigen::Vector3d> latest_lidar_points_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  rclcpp::Time last_bbox_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_lidar_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};

  uint64_t control_loop_count_{0};

  StateEstimator state_estimator_;
  TargetLocalizer target_localizer_;
  MotionController motion_controller_;
  VelocityGuard velocity_guard_;
  bool target_lost_latched_{false};
#if ONI_NAV_WITH_ACADOS
  NmpcSolver nmpc_solver_;
#endif
  bool nmpc_enabled_{false};
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__NAV_CONTROLLER_NODE_HPP_
