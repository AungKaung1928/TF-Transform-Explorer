#ifndef TF_EXPLORER__PATROL_NODE_HPP_
#define TF_EXPLORER__PATROL_NODE_HPP_

#include <chrono>
#include <random>
#include <stdexcept>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace tf_explorer
{

// Sends random NavigateToPose goals inside a 2 x 2 m area, one after the other.
class PatrolNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  explicit PatrolNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("patrol_node", options)
  {
    // Read once below: refuse a later `ros2 param set` instead of ignoring it.
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    startup_delay_ = declare_parameter("startup_delay", 15.0, fixed);   // s, for Nav2 to activate
    retry_delay_ = declare_parameter("retry_delay", 2.0, fixed);        // s between goals
    goal_timeout_ = declare_parameter("goal_timeout", 120.0, fixed);    // s for one goal
    if (!(goal_timeout_ > 0.0)) {
      throw std::invalid_argument("goal_timeout must be > 0");
    }
    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    // A Nav2 that dies during a goal sends no result: without this limit the patrol waits for ever.
    goal_limit_timer_ = create_wall_timer(
      std::chrono::duration<double>(goal_timeout_),
      [this]() {
        RCLCPP_WARN(get_logger(), "No result after %.0f s, trying another...", goal_timeout_);
        end_goal();
      });
    goal_limit_timer_->cancel();

    RCLCPP_INFO(get_logger(), "Patrol node started. Waiting %.1f seconds for Nav2...", startup_delay_);
    startup_timer_ = create_wall_timer(
      std::chrono::duration<double>(startup_delay_),
      [this]() {
        startup_timer_->cancel();
        RCLCPP_INFO(get_logger(), "Starting patrol!");
        send_next_goal();
      });

    // Created once and only reset() later: creating a timer on a shut-down context throws.
    goal_timer_ = create_wall_timer(
      std::chrono::duration<double>(retry_delay_),
      [this]() {
        goal_timer_->cancel();
        send_next_goal();
      });
    goal_timer_->cancel();
  }

private:
  // False once Ctrl+C or rclcpp::shutdown() has ended this node's context.
  bool running() {return rclcpp::ok(get_node_base_interface()->get_context());}

  void send_next_goal()
  {
    if (!running()) {
      return;
    }
    // Not the blocking wait_for_action_server(): this runs inside a timer callback, and a
    // blocked callback keeps the executor from handling anything else, shutdown included.
    if (!client_->action_server_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Nav2 action server not available, retrying...");
      schedule_next_goal();
      return;
    }

    // Random goal within safe area
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis_x(-1.0, 1.0);
    std::uniform_real_distribution<> dis_y(-1.0, 1.0);

    auto goal = NavigateToPose::Goal();
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = dis_x(gen);
    goal.pose.pose.position.y = dis_y(gen);
    goal.pose.pose.orientation.w = 1.0;

    RCLCPP_INFO(
      get_logger(), "Going to (%.2f, %.2f)",
      goal.pose.pose.position.x, goal.pose.pose.position.y);

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.result_callback = [this, id = goal_id_](const auto & result) {
        if (id != goal_id_) {
          return;   // late result of a goal the patrol has given up
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "Goal reached!");
        } else {
          RCLCPP_WARN(get_logger(), "Goal failed, trying another...");
        }
        end_goal();
      };
    // A rejected goal never reaches result_callback: without this the patrol stops for good.
    options.goal_response_callback = [this, id = goal_id_](const auto & goal_handle) {
        if (!goal_handle && id == goal_id_) {
          RCLCPP_WARN(get_logger(), "Goal rejected, trying another...");
          end_goal();
        }
      };

    client_->async_send_goal(goal, options);
    goal_limit_timer_->reset();
  }

  void end_goal()
  {
    goal_limit_timer_->cancel();
    ++goal_id_;
    schedule_next_goal();
  }

  void schedule_next_goal()
  {
    if (!running()) {
      return;
    }
    goal_timer_->reset();   // fires once, retry_delay from now
  }

  double startup_delay_;
  double retry_delay_;
  double goal_timeout_;
  uint64_t goal_id_{0};
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  rclcpp::TimerBase::SharedPtr goal_timer_;
  rclcpp::TimerBase::SharedPtr goal_limit_timer_;
};

}  // namespace tf_explorer

#endif  // TF_EXPLORER__PATROL_NODE_HPP_
