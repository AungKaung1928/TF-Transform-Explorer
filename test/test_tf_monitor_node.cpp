// TFMonitorNode's pose trail: /pose_history must carry the frame the odometry poses are in
// and keep only the newest 100 poses.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "tf_explorer/tf_monitor_node.hpp"

using namespace std::chrono_literals;

TEST(TFMonitorNode, PoseHistoryKeepsTheOdometryFrame)
{
  rclcpp::init(0, nullptr);
  {
    auto monitor = std::make_shared<tf_explorer::TFMonitorNode>();
    auto helper = std::make_shared<rclcpp::Node>("pose_history_probe");
    auto odom_pub = helper->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    geometry_msgs::msg::PoseArray::SharedPtr last;
    auto sub = helper->create_subscription<geometry_msgs::msg::PoseArray>(
      "/pose_history", 10,
      [&last](geometry_msgs::msg::PoseArray::SharedPtr msg) {last = msg;});

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(monitor);
    exec.add_node(helper);

    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.pose.pose.position.x = 1.5;
    odom.pose.pose.orientation.z = 0.6;
    odom.pose.pose.orientation.w = 0.8;

    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!last && std::chrono::steady_clock::now() < end) {
      odom_pub->publish(odom);   // repeated: the first messages can leave before discovery
      exec.spin_once(50ms);
    }

    ASSERT_TRUE(last);
    EXPECT_EQ(last->header.frame_id, "odom");
    ASSERT_FALSE(last->poses.empty());
    EXPECT_DOUBLE_EQ(last->poses.back().position.x, 1.5);
    EXPECT_DOUBLE_EQ(last->poses.back().orientation.z, 0.6);
    EXPECT_DOUBLE_EQ(last->poses.back().orientation.w, 0.8);
    EXPECT_LT((helper->now() - last->header.stamp).seconds(), 15.0);   // stamped when published
  }
  rclcpp::shutdown();
}

TEST(TFMonitorNode, PoseHistoryKeepsOnlyTheNewest100Poses)
{
  rclcpp::init(0, nullptr);
  {
    auto monitor = std::make_shared<tf_explorer::TFMonitorNode>();
    auto helper = std::make_shared<rclcpp::Node>("pose_history_cap_probe");
    auto odom_pub = helper->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    geometry_msgs::msg::PoseArray::SharedPtr last;
    auto sub = helper->create_subscription<geometry_msgs::msg::PoseArray>(
      "/pose_history", 10,
      [&last](geometry_msgs::msg::PoseArray::SharedPtr msg) {last = msg;});

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(monitor);
    exec.add_node(helper);

    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.pose.pose.orientation.w = 1.0;

    // discovery first: repeat until a trail comes back (these x = -1 poses get pushed out below)
    odom.pose.pose.position.x = -1.0;
    auto end = std::chrono::steady_clock::now() + 10s;
    while (!last && std::chrono::steady_clock::now() < end) {
      odom_pub->publish(odom);
      exec.spin_once(50ms);
    }
    ASSERT_TRUE(last);

    // then one pose at a time, each awaited, so none is dropped on the way
    for (int i = 0; i < 150; ++i) {
      const double x = i;
      odom.pose.pose.position.x = x;
      odom_pub->publish(odom);
      end = std::chrono::steady_clock::now() + 5s;
      while (!(!last->poses.empty() && last->poses.back().position.x == x) &&
        std::chrono::steady_clock::now() < end)
      {
        exec.spin_once(50ms);
      }
      ASSERT_DOUBLE_EQ(last->poses.back().position.x, x) << "pose " << i << " never came back";
    }

    ASSERT_EQ(last->poses.size(), 100u);
    EXPECT_DOUBLE_EQ(last->poses.front().position.x, 50.0);   // 0..49 and the -1 poses dropped, oldest first
    EXPECT_DOUBLE_EQ(last->poses.back().position.x, 149.0);
  }
  rclcpp::shutdown();
}
