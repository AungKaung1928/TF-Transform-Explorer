#include "tf_explorer/simple_wiggle_recovery.hpp"
#include <stdexcept>

namespace tf_explorer
{

SimpleWiggleRecovery::SimpleWiggleRecovery(const rclcpp::NodeOptions & options)
: Node("simple_wiggle_recovery", options)
{
  // Read once below: refuse a later `ros2 param set` instead of ignoring it.
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  this->declare_parameter("wiggle_speed", 0.5, fixed);
  this->declare_parameter("wiggle_duration", 0.5, fixed);
  this->declare_parameter("wiggle_count", 3, fixed);

  wiggle_speed_ = this->get_parameter("wiggle_speed").as_double();
  wiggle_duration_ = this->get_parameter("wiggle_duration").as_double();
  wiggle_count_ = this->get_parameter("wiggle_count").as_int();
  // Speed or duration <= 0, or count < 1, means the robot never wiggles: refuse it at start-up.
  if (!(wiggle_speed_ > 0.0) || !(wiggle_duration_ > 0.0) || wiggle_count_ < 1) {
    throw std::invalid_argument("wiggle_speed and wiggle_duration must be > 0, wiggle_count >= 1");
  }

  // Create velocity publisher
  vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  // Timer for wiggle control (10 Hz)
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&SimpleWiggleRecovery::timer_callback, this));

  // Start wiggling immediately
  is_wiggling_ = true;
  wiggle_start_time_ = this->now();

  // Ctrl+C during a turn: a base that keeps its last command would turn for ever. Before the
  // shutdown, because nothing can be published after it.
  shutdown_handle_ = this->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      if (is_wiggling_) {
        stop_robot();
        vel_pub_->wait_for_all_acked(std::chrono::milliseconds(500));
      }
    });

  RCLCPP_INFO(this->get_logger(),
    "Wiggle Recovery started: speed=%.2f, duration=%.2f, count=%d",
    wiggle_speed_, wiggle_duration_, wiggle_count_);
}

SimpleWiggleRecovery::~SimpleWiggleRecovery()
{
  this->get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
}

void SimpleWiggleRecovery::stop_robot()
{
  vel_pub_->publish(geometry_msgs::msg::Twist());
  is_wiggling_ = false;
}

void SimpleWiggleRecovery::timer_callback()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!is_wiggling_) {
    return;
  }

  // Check if current wiggle direction is done
  double elapsed = (this->now() - wiggle_start_time_).seconds();
  if (elapsed >= wiggle_duration_) {
    wiggle_left_ = !wiggle_left_;
    current_wiggle_++;
    wiggle_start_time_ = this->now();
    RCLCPP_DEBUG(this->get_logger(), "Switching direction, wiggle #%d", current_wiggle_);
  }

  // All wiggles done: checked after the switch, so no command goes out in a direction past the last one
  if (current_wiggle_ >= wiggle_count_ * 2) {
    RCLCPP_INFO(this->get_logger(), "Wiggle Recovery complete!");
    stop_robot();
    return;
  }

  // Publish velocity
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = wiggle_left_ ? wiggle_speed_ : -wiggle_speed_;
  vel_pub_->publish(cmd);
}

}  // namespace tf_explorer

#ifndef TF_EXPLORER_NO_MAIN   // defined by the unit test build
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<tf_explorer::SimpleWiggleRecovery>();
  
  // Spins until Ctrl+C: the node stays up, idle, after the wiggle is done
  rclcpp::spin(node);
  
  rclcpp::shutdown();
  return 0;
}
#endif
