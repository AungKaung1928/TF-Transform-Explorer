// TFAnomalyDetector on real /tf traffic: what it reports on /tf_diagnostics for a missing,
// a fresh, a jumping, a stale and a static map -> odom transform, and without a running /clock
// (defaults: max age 1.0 s, max jump 0.5 m).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "tf_explorer/msg/tf_diagnostics.hpp"
#include "tf_explorer/tf_anomaly_detector.hpp"

using tf_explorer::msg::TFDiagnostics;
using namespace std::chrono_literals;

class TFAnomalyDetectorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    detector_ = std::make_shared<tf_explorer::TFAnomalyDetector>();
    probe_ = std::make_shared<rclcpp::Node>("tf_diagnostics_probe");
    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(probe_);
    sub_ = probe_->create_subscription<TFDiagnostics>(
      "/tf_diagnostics", 30,
      [this](TFDiagnostics::SharedPtr msg) {
        if (msg->parent_frame == "map" && msg->child_frame == child_ && wanted_(*msg)) {
          found_ = msg;
        }
      });
    exec_.add_node(detector_);
    exec_.add_node(probe_);
  }

  static geometry_msgs::msg::TransformStamped map_to_odom(double x, const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = "map";
    t.child_frame_id = "odom";
    t.transform.translation.x = x;
    t.transform.rotation.w = 1.0;
    return t;
  }

  void send_map_to_odom(double x, double age_s)
  {
    broadcaster_->sendTransform(
      map_to_odom(x, probe_->now() - rclcpp::Duration::from_seconds(age_s)));
  }

  // Keeps the first detector alive: Humble's TransformListener hangs in its destructor when that
  // runs before its thread has started to spin.
  void use_sim_time()
  {
    exec_.remove_node(detector_);
    wall_time_detector_ = detector_;
    detector_ = std::make_shared<tf_explorer::TFAnomalyDetector>(
      rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}}));
    exec_.add_node(detector_);
  }

  // Spins up to 10 s, calling `publish` each round, until a map -> child_ report matches `wanted`.
  TFDiagnostics::SharedPtr wait_for(
    std::function<bool(const TFDiagnostics &)> wanted, std::function<void()> publish = []() {})
  {
    wanted_ = wanted;
    found_.reset();
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!found_ && std::chrono::steady_clock::now() < end) {
      publish();
      exec_.spin_once(20ms);
    }
    return found_;
  }

  std::shared_ptr<tf_explorer::TFAnomalyDetector> detector_;
  std::shared_ptr<tf_explorer::TFAnomalyDetector> wall_time_detector_;
  rclcpp::Node::SharedPtr probe_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<TFDiagnostics>::SharedPtr sub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::function<bool(const TFDiagnostics &)> wanted_ = [](const TFDiagnostics &) {return false;};
  TFDiagnostics::SharedPtr found_;
  std::string child_{"odom"};
};

static std::string g_log;

static void keep_log(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  char line[512];
  va_list copy;
  va_copy(copy, *args);
  vsnprintf(line, sizeof(line), format, copy);
  va_end(copy);
  g_log += std::string(line) + "\n";
}

// One log line per transform: a missing map -> odom must not hide that odom -> base_link is missing too.
TEST_F(TFAnomalyDetectorTest, EveryMissingTransformIsNamedInTheLog)
{
  const auto before = rcutils_logging_get_output_handler();
  g_log.clear();
  rcutils_logging_set_output_handler(keep_log);
  const auto end = std::chrono::steady_clock::now() + 2s;   // several checks at 2 Hz
  while (std::chrono::steady_clock::now() < end) {
    exec_.spin_once(20ms);
  }
  rcutils_logging_set_output_handler(before);
  for (const char * link : {"map->odom", "odom->base_link", "map->base_link"}) {
    const std::string line = std::string("MISSING: ") + link;
    const auto first = g_log.find(line);
    EXPECT_NE(first, std::string::npos) << link << " is not in the log";
    // still limited to one line in 5 s
    EXPECT_EQ(g_log.find(line, first + 1), std::string::npos) << link << " is logged at every check";
  }
}

TEST_F(TFAnomalyDetectorTest, MissingTransformIsUnhealthy)
{
  auto d = wait_for([](const TFDiagnostics &) {return true;});
  ASSERT_TRUE(d);
  EXPECT_FALSE(d->is_healthy);
  EXPECT_EQ(d->status_message.rfind("MISSING", 0), 0u) << d->status_message;
  EXPECT_DOUBLE_EQ(d->transform_age_seconds, -1.0);
}

TEST_F(TFAnomalyDetectorTest, FreshTransformIsHealthyThenAJumpIsReported)
{
  auto ok = wait_for(
    [](const TFDiagnostics & m) {return m.status_message == "OK";},
    [this]() {send_map_to_odom(0.0, 0.0);});
  ASSERT_TRUE(ok);
  EXPECT_TRUE(ok->is_healthy);
  EXPECT_FALSE(ok->jump_detected);
  EXPECT_LT(ok->transform_age_seconds, 1.0);

  auto jump = wait_for(
    [](const TFDiagnostics & m) {return m.jump_detected;},
    [this]() {send_map_to_odom(1.0, 0.0);});
  ASSERT_TRUE(jump);
  EXPECT_FALSE(jump->is_healthy);
  EXPECT_NEAR(jump->position_jump_meters, 1.0, 1e-9);
  EXPECT_EQ(jump->status_message.rfind("JUMP", 0), 0u) << jump->status_message;
}

TEST_F(TFAnomalyDetectorTest, OldTransformIsStale)
{
  auto stale = wait_for(
    [](const TFDiagnostics & m) {return m.transform_age_seconds > 0.0;},
    [this]() {send_map_to_odom(0.0, 5.0);});
  ASSERT_TRUE(stale);
  EXPECT_FALSE(stale->is_healthy);
  EXPECT_GT(stale->transform_age_seconds, 1.0);
  EXPECT_EQ(stale->status_message.rfind("STALE", 0), 0u) << stale->status_message;
}

// The jump is the distance to the previous position on all three axes, and only above 0.5 m a fault.
TEST_F(TFAnomalyDetectorTest, SmallMovesAreHealthyAndAJumpCountsEveryAxis)
{
  const auto send = [this](double x, double y, double z) {
      auto t = map_to_odom(x, probe_->now());
      t.transform.translation.y = y;
      t.transform.translation.z = z;
      broadcaster_->sendTransform(t);
    };
  const auto moved = [](const TFDiagnostics & m) {return m.position_jump_meters > 0.01;};
  ASSERT_TRUE(
    wait_for(
      [](const TFDiagnostics & m) {return m.status_message == "OK";},
      [&]() {send(0.0, 0.0, 0.0);}));
  for (const double x : {0.3, 0.6}) {   // 0.6 m from the start, but never more than 0.3 m at once
    auto step = wait_for(moved, [&]() {send(x, 0.0, 0.0);});
    ASSERT_TRUE(step);
    EXPECT_NEAR(step->position_jump_meters, 0.3, 1e-9);
    EXPECT_FALSE(step->jump_detected);
    EXPECT_TRUE(step->is_healthy) << step->status_message;
  }
  auto jump = wait_for(moved, [&]() {send(0.6, 0.6, 0.8);});
  ASSERT_TRUE(jump);
  EXPECT_NEAR(jump->position_jump_meters, 1.0, 1e-9);
  EXPECT_TRUE(jump->jump_detected);
  // the report carries its time and the two limits
  EXPECT_LT(std::abs((probe_->now() - jump->header.stamp).seconds()), 5.0);
  EXPECT_DOUBLE_EQ(jump->max_allowed_age_seconds, 1.0);
  EXPECT_DOUBLE_EQ(jump->max_allowed_jump_meters, 0.5);
}

// Each pair of frames is compared with its own last position: base_link 3 m from odom is no jump.
TEST_F(TFAnomalyDetectorTest, PairsDoNotShareTheirLastPosition)
{
  const auto publish = [this]() {
      auto far = map_to_odom(3.0, probe_->now());
      far.header.frame_id = "odom";
      far.child_frame_id = "base_link";
      send_map_to_odom(0.0, 0.0);
      broadcaster_->sendTransform(far);
    };
  const auto known = [](const TFDiagnostics & m) {return m.transform_age_seconds != -1.0;};
  for (const char * child : {"odom", "base_link", "odom", "base_link"}) {
    child_ = child;
    auto d = wait_for(known, publish);
    ASSERT_TRUE(d) << child;
    EXPECT_TRUE(d->is_healthy) << child << ": " << d->status_message;
  }
}

// The limit is 1.0 s on both sides, so 2 s is already too much.
TEST_F(TFAnomalyDetectorTest, TwoSecondsOldOrAheadIsUnhealthy)
{
  auto stale = wait_for(
    [](const TFDiagnostics & m) {return m.transform_age_seconds > 0.0;},
    [this]() {send_map_to_odom(0.0, 2.0);});
  ASSERT_TRUE(stale);
  EXPECT_EQ(stale->status_message.rfind("STALE", 0), 0u) << stale->status_message;
  auto future = wait_for(
    [](const TFDiagnostics & m) {return m.transform_age_seconds < -1.1;},
    [this]() {send_map_to_odom(0.0, -2.0);});
  ASSERT_TRUE(future);
  EXPECT_EQ(future->status_message.rfind("FUTURE", 0), 0u) << future->status_message;
}

// A chain is static only when every link is: here map -> odom is static, odom -> base_link is old.
TEST_F(TFAnomalyDetectorTest, OneStaticLinkDoesNotHideAnOldOne)
{
  tf2_ros::StaticTransformBroadcaster static_broadcaster(probe_);
  static_broadcaster.sendTransform(map_to_odom(0.0, probe_->now()));
  child_ = "base_link";
  auto d = wait_for(
    [](const TFDiagnostics & m) {return m.status_message.rfind("MISSING", 0) != 0;},
    [this]() {
      auto old = map_to_odom(0.0, probe_->now() - rclcpp::Duration::from_seconds(5.0));
      old.header.frame_id = "odom";
      old.child_frame_id = "base_link";
      broadcaster_->sendTransform(old);
    });
  ASSERT_TRUE(d);
  EXPECT_FALSE(d->is_healthy);
  EXPECT_EQ(d->status_message.rfind("STALE", 0), 0u) << d->status_message;
}

TEST_F(TFAnomalyDetectorTest, NonPositiveThresholdIsRefused)
{
  for (const char * name : {"max_transform_age", "max_position_jump"}) {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({rclcpp::Parameter(name, 0.0)});
    EXPECT_THROW(tf_explorer::TFAnomalyDetector{opts}, std::invalid_argument) << name;
  }
}

// tf2 returns stamp 0 for a chain of static transforms: its age is not a fault.
TEST_F(TFAnomalyDetectorTest, StaticTransformIsHealthy)
{
  tf2_ros::StaticTransformBroadcaster static_broadcaster(probe_);
  static_broadcaster.sendTransform(map_to_odom(0.0, probe_->now()));
  auto d = wait_for(
    [](const TFDiagnostics & m) {return m.status_message.rfind("MISSING", 0) != 0;});
  ASSERT_TRUE(d);
  EXPECT_TRUE(d->is_healthy) << d->status_message;
  EXPECT_EQ(d->status_message.rfind("OK: static", 0), 0u) << d->status_message;
  EXPECT_DOUBLE_EQ(d->transform_age_seconds, 0.0);
}

// A broadcaster on /tf that forgets the stamp also gives stamp 0, but that is a real fault.
TEST_F(TFAnomalyDetectorTest, UnstampedDynamicTransformIsStale)
{
  auto d = wait_for(
    [](const TFDiagnostics & m) {return m.status_message.rfind("MISSING", 0) != 0;},
    [this]() {broadcaster_->sendTransform(map_to_odom(0.0, rclcpp::Time(0)));});
  ASSERT_TRUE(d);
  EXPECT_FALSE(d->is_healthy);
  EXPECT_EQ(d->status_message.rfind("STALE", 0), 0u) << d->status_message;
}

// use_sim_time without a /clock message: now() stays 0 and no age can be computed.
TEST_F(TFAnomalyDetectorTest, NoClockIsUnhealthyUntilTheClockRuns)
{
  use_sim_time();

  auto d = wait_for(
    [](const TFDiagnostics & m) {return m.status_message.rfind("MISSING", 0) != 0;},
    [this]() {send_map_to_odom(0.0, 0.0);});
  ASSERT_TRUE(d);
  EXPECT_FALSE(d->is_healthy);
  EXPECT_EQ(d->status_message.rfind("NO CLOCK", 0), 0u) << d->status_message;
  EXPECT_DOUBLE_EQ(d->transform_age_seconds, -1.0);

  auto clock_pub = probe_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  rosgraph_msgs::msg::Clock clock;
  clock.clock = probe_->now();
  auto ok = wait_for(
    [](const TFDiagnostics & m) {return m.status_message == "OK";},
    [&]() {
      clock_pub->publish(clock);
      broadcaster_->sendTransform(map_to_odom(0.0, clock.clock));
    });
  ASSERT_TRUE(ok);
  EXPECT_TRUE(ok->is_healthy);
}

// A stamp from a wrong clock can lie ahead of now(): its age is negative, so it never became stale.
// Localisers stamp map -> odom a little ahead on purpose, so a small lead is not a fault.
TEST_F(TFAnomalyDetectorTest, FutureTransformIsUnhealthyButASmallLeadIsNot)
{
  auto ok = wait_for(
    [](const TFDiagnostics & m) {return m.transform_age_seconds < -0.1 && m.is_healthy;},
    [this]() {send_map_to_odom(0.0, -0.5);});
  ASSERT_TRUE(ok);
  EXPECT_EQ(ok->status_message, "OK");

  auto future = wait_for(
    [](const TFDiagnostics & m) {return m.transform_age_seconds < -1.0;},
    [this]() {send_map_to_odom(0.0, -5.0);});
  ASSERT_TRUE(future);
  EXPECT_FALSE(future->is_healthy);
  EXPECT_EQ(future->status_message.rfind("FUTURE", 0), 0u) << future->status_message;
}

// When /clock stops, now() stops with it and the last transform would stay fresh for ever.
TEST_F(TFAnomalyDetectorTest, StoppedClockIsUnhealthyUntilItRunsAgain)
{
  use_sim_time();
  auto clock_pub = probe_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  const auto is_ok = [](const TFDiagnostics & m) {return m.status_message == "OK";};
  const auto run = [&]() {
      rosgraph_msgs::msg::Clock clock;
      clock.clock = probe_->now();
      clock_pub->publish(clock);
      broadcaster_->sendTransform(map_to_odom(0.0, clock.clock));
    };
  ASSERT_TRUE(wait_for(is_ok, run));

  auto stopped = wait_for([](const TFDiagnostics & m) {return !m.is_healthy;});
  ASSERT_TRUE(stopped) << "still healthy 10 s after the last /clock message";
  EXPECT_EQ(stopped->status_message.rfind("CLOCK STOPPED", 0), 0u) << stopped->status_message;
  EXPECT_DOUBLE_EQ(stopped->transform_age_seconds, -1.0);

  EXPECT_TRUE(wait_for(is_ok, run));
}

// Parameters are read once at start-up, so a later `ros2 param set` must fail, not be ignored.
TEST_F(TFAnomalyDetectorTest, ParametersCannotBeChangedLater)
{
  for (const char * name : {"max_transform_age", "max_position_jump"}) {
    EXPECT_FALSE(detector_->set_parameter(rclcpp::Parameter(name, 3.0)).successful) << name;
  }
  // Do not destroy the detector right after its start, see use_sim_time().
  EXPECT_TRUE(wait_for([](const TFDiagnostics &) {return true;}));
}
