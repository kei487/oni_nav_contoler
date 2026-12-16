#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace oni_nav_controller
{

namespace
{

rclcpp::Duration positive_duration(double seconds, const std::string & parameter)
{
  const auto max_duration = std::chrono::duration<double>(std::chrono::nanoseconds::max());
  if (!std::isfinite(seconds) || seconds < 1e-9 || seconds >= max_duration.count()) {
    throw std::invalid_argument(parameter + " must produce a valid positive duration");
  }
  return rclcpp::Duration::from_nanoseconds(std::llround(seconds * 1e9));
}

}  // namespace

class CmdVelOdomNode : public rclcpp::Node
{
public:
  CmdVelOdomNode()
  : Node("cmd_vel_odom_node", rclcpp::NodeOptions().use_clock_thread(false)),
    cmd_timeout_(positive_duration(
        declare_parameter<double>("cmd_vel_timeout", 0.5), "cmd_vel_timeout")),
    last_update_(now()),
    last_command_(last_update_)
  {
    auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    auto base_frame = declare_parameter<std::string>("base_frame_id", "base_link");
    const auto publish_rate = declare_parameter<double>("publish_rate_hz", 20.0);
    const auto period = positive_duration(1.0 / publish_rate, "publish_rate_hz");
    const auto nav_node_name = declare_parameter<std::string>("nav_node_name", "");
    if (!nav_node_name.empty() &&
      !use_nav_configuration(nav_node_name, cmd_vel_topic, odom_topic, base_frame))
    {
      return;
    }

    odom_.header.frame_id = declare_parameter<std::string>("odom_frame_id", "odom");
    odom_.child_frame_id = base_frame;
    last_update_ = now();
    last_command_ = last_update_;
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic, rclcpp::QoS(1).best_effort(),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {on_command(*msg);});

    // /clock updates and the node callbacks run in the same executor thread.
    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_backward.nanoseconds = -1;
    clock_jump_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t &) {velocity_ = geometry_msgs::msg::Twist{};},
      threshold);
    timer_ = rclcpp::create_timer(
      this, get_clock(), period, [this]() {publish_odom();});
  }

private:
  bool use_nav_configuration(
    const std::string & nav_node_name, std::string & cmd_vel_topic, std::string & odom_topic,
    std::string & base_frame)
  {
    // Query the resolved parameters so both nodes use ROS's YAML and override precedence.
    auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, nav_node_name);
    if (!client->wait_for_service()) {
      return false;
    }
    auto request = client->get_parameters(
      {"cmd_vel_topic", "odom_topic", "base_frame", "use_sim_time"});
    if (rclcpp::spin_until_future_complete(get_node_base_interface(), request) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      return false;
    }

    const auto & parameters = request.get();
    cmd_vel_topic = rclcpp::expand_topic_or_service_name(
      parameters.at(0).as_string(), nav_node_name, get_namespace());
    odom_topic = rclcpp::expand_topic_or_service_name(
      parameters.at(1).as_string(), nav_node_name, get_namespace());
    base_frame = parameters.at(2).as_string();
    const auto result = set_parameters_atomically(
      {
        rclcpp::Parameter("cmd_vel_topic", cmd_vel_topic),
        rclcpp::Parameter("odom_topic", odom_topic),
        rclcpp::Parameter("base_frame_id", base_frame),
        rclcpp::Parameter("use_sim_time", parameters.at(3).as_bool()),
      });
    if (!result.successful) {
      throw std::runtime_error("Could not apply navigation parameters: " + result.reason);
    }
    return true;
  }

  void on_command(const geometry_msgs::msg::Twist & command)
  {
    if (!get_clock()->started()) {
      return;
    }
    const auto stamp = now();
    integrate_to(stamp);
    last_command_ = stamp;
    velocity_ = geometry_msgs::msg::Twist{};
    if (std::isfinite(command.linear.x) && std::isfinite(command.linear.y) &&
      std::isfinite(command.angular.z))
    {
      velocity_.linear.x = command.linear.x;
      velocity_.linear.y = command.linear.y;
      velocity_.angular.z = command.angular.z;
    }
  }

  void integrate_to(const rclcpp::Time & stamp)
  {
    if (stamp < last_update_) {
      velocity_ = geometry_msgs::msg::Twist{};
      last_update_ = stamp;
      return;
    }

    // Hold the previous body-frame command until the next command or its timeout.
    const auto remaining = cmd_timeout_ - (last_update_ - last_command_);
    const auto elapsed = stamp - last_update_;
    const double dt = std::max(0.0, std::min(remaining, elapsed).seconds());
    const double half_turn = 0.5 * velocity_.angular.z * dt;
    // The sinc factor gives the exact displacement for constant body-frame velocity.
    const double scale = half_turn == 0.0 ? dt : dt * std::sin(half_turn) / half_turn;
    const double cos_heading = std::cos(yaw_ + half_turn);
    const double sin_heading = std::sin(yaw_ + half_turn);
    auto & position = odom_.pose.pose.position;
    position.x += scale * (cos_heading * velocity_.linear.x - sin_heading * velocity_.linear.y);
    position.y += scale * (sin_heading * velocity_.linear.x + cos_heading * velocity_.linear.y);
    yaw_ = std::remainder(yaw_ + 2.0 * half_turn, 2.0 * std::acos(-1.0));

    last_update_ = stamp;
    if (elapsed >= remaining) {
      velocity_ = geometry_msgs::msg::Twist{};
    }
  }

  void publish_odom()
  {
    const auto stamp = now();
    integrate_to(stamp);
    odom_.header.stamp = stamp;
    odom_.pose.pose.orientation.z = std::sin(0.5 * yaw_);
    odom_.pose.pose.orientation.w = std::cos(0.5 * yaw_);
    odom_.twist.twist = velocity_;
    odom_pub_->publish(odom_);
  }

  const rclcpp::Duration cmd_timeout_;
  rclcpp::Time last_update_;
  rclcpp::Time last_command_;
  double yaw_{0.0};
  geometry_msgs::msg::Twist velocity_;
  nav_msgs::msg::Odometry odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace oni_nav_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<oni_nav_controller::CmdVelOdomNode>();
  if (rclcpp::ok()) {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
