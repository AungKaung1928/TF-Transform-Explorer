// PatrolNode against a fake NavigateToPose server: the patrol must go on after a rejected
// goal, after a finished goal, when the server only appears later, and when it dies during a goal.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "tf_explorer/patrol_node.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
using namespace std::chrono_literals;

// Rejects the first `reject_first` goals, then accepts and succeeds every goal at once.
class FakeNav : public rclcpp::Node
{
public:
  explicit FakeNav(int reject_first)
  : Node("fake_nav"), reject_first_(reject_first)
  {
    server_ = rclcpp_action::create_server<NavigateToPose>(
      this, "navigate_to_pose",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal> goal) {
        poses.push_back(goal->pose);
        return ++goals <= reject_first_ ?
               rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> handle) {
        workers_.emplace_back(
          [handle]() {handle->succeed(std::make_shared<NavigateToPose::Result>());});
      });
  }

  ~FakeNav() override
  {
    for (auto & worker : workers_) {
      worker.join();
    }
  }

  std::atomic<int> goals{0};
  std::vector<geometry_msgs::msg::PoseStamped> poses;   // read it only after spinning

private:
  int reject_first_;
  std::vector<std::thread> workers_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr server_;
};

// Accepts every goal and never answers, like a Nav2 that dies while the robot drives.
class SilentNav : public rclcpp::Node
{
public:
  SilentNav()
  : Node("silent_nav")
  {
    server_ = rclcpp_action::create_server<NavigateToPose>(
      this, "navigate_to_pose",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::REJECT;},
      [this](std::shared_ptr<GoalHandle> handle) {accepted.push_back(handle);});
  }

  std::vector<std::shared_ptr<GoalHandle>> accepted;   // destroyed after server_, so no result is sent

private:
  rclcpp_action::Server<NavigateToPose>::SharedPtr server_;
};

class PatrolNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static std::shared_ptr<tf_explorer::PatrolNode> fast_patrol()
  {
    return std::make_shared<tf_explorer::PatrolNode>(
      rclcpp::NodeOptions().parameter_overrides(
        {{"startup_delay", 0.1}, {"retry_delay", 0.1}, {"goal_timeout", 2.0}}));
  }

  template<typename Done>
  static void spin_until(rclcpp::Executor & exec, Done done, std::chrono::seconds limit)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {
      exec.spin_some(50ms);
    }
  }
};

TEST_F(PatrolNodeTest, GoesOnAfterRejectedAndFinishedGoals)
{
  auto nav = std::make_shared<FakeNav>(1);
  auto patrol = fast_patrol();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(nav);
  exec.add_node(patrol);

  // goal 1 is rejected, goal 2 exists only if a rejection is retried,
  // goal 3 only if a finished goal is followed by the next one
  spin_until(exec, [&]() {return nav->goals >= 3;}, 20s);
  EXPECT_GE(nav->goals, 3);

  // every goal is a pose in the map, inside the 2 x 2 m area, and a new one each time
  ASSERT_GE(nav->poses.size(), 3u);
  for (size_t i = 0; i < nav->poses.size(); ++i) {
    const auto & p = nav->poses[i];
    EXPECT_EQ(p.header.frame_id, "map");
    EXPECT_LE(std::abs(p.pose.position.x), 1.0);
    EXPECT_LE(std::abs(p.pose.position.y), 1.0);
    EXPECT_EQ(p.pose.orientation.w, 1.0);
    if (i > 0) {
      EXPECT_NE(p.pose.position.x, nav->poses[i - 1].pose.position.x);
    }
  }
}

TEST_F(PatrolNodeTest, GoesOnWhenTheServerAppearsLate)
{
  auto patrol = fast_patrol();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(patrol);
  spin_until(exec, []() {return false;}, 7s);   // one 5 s server wait times out in here

  auto nav = std::make_shared<FakeNav>(0);
  exec.add_node(nav);
  spin_until(exec, [&]() {return nav->goals >= 1;}, 20s);
  EXPECT_GE(nav->goals, 1);
}

TEST_F(PatrolNodeTest, GoesOnWhenTheServerDiesDuringAGoal)
{
  auto patrol = fast_patrol();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(patrol);

  auto silent = std::make_shared<SilentNav>();
  exec.add_node(silent);
  spin_until(exec, [&]() {return !silent->accepted.empty();}, 20s);
  ASSERT_FALSE(silent->accepted.empty());
  spin_until(exec, []() {return false;}, 1s);   // the patrol has its goal accepted
  exec.remove_node(silent);
  silent.reset();

  auto nav = std::make_shared<FakeNav>(0);   // Nav2 is started again
  exec.add_node(nav);
  spin_until(exec, [&]() {return nav->goals >= 2;}, 20s);
  EXPECT_GE(nav->goals, 2);
}

// Parameters are read once at start-up, so a later `ros2 param set` must fail, not be ignored.
TEST_F(PatrolNodeTest, ParametersCannotBeChangedLater)
{
  auto patrol = fast_patrol();
  for (const char * name : {"startup_delay", "retry_delay", "goal_timeout"}) {
    EXPECT_FALSE(patrol->set_parameter(rclcpp::Parameter(name, 5.0)).successful) << name;
  }
}
