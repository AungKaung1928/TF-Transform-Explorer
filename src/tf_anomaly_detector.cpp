#include "tf_explorer/tf_anomaly_detector.hpp"
#include <cmath>
#include <stdexcept>
#include <tf2_ros/qos.hpp>

namespace tf_explorer
{

TFAnomalyDetector::TFAnomalyDetector(const rclcpp::NodeOptions & options)
: Node("tf_anomaly_detector", options)
{
  // Read once below: refuse a later `ros2 param set` instead of ignoring it.
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  this->declare_parameter("max_transform_age", 1.0, fixed);
  this->declare_parameter("max_position_jump", 0.5, fixed);
  
  max_transform_age_ = this->get_parameter("max_transform_age").as_double();
  max_position_jump_ = this->get_parameter("max_position_jump").as_double();
  // A threshold <= 0 would flag every lookup as stale or jumping: refuse it at start-up.
  if (!(max_transform_age_ > 0.0) || !(max_position_jump_ > 0.0)) {
    throw std::invalid_argument("max_transform_age and max_position_jump must be > 0");
  }
  
  // Initialize TF
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
  static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", tf2_ros::StaticListenerQoS(),
    [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
      for (const auto & t : msg->transforms) {
        static_frames_.insert(t.child_frame_id);
      }
    });
  
  // Create publisher for our CUSTOM message
  diagnostics_pub_ = this->create_publisher<tf_explorer::msg::TFDiagnostics>(
    "/tf_diagnostics", 10);
  
  // Check transforms at 2 Hz
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&TFAnomalyDetector::check_transforms, this));
  
  RCLCPP_INFO(this->get_logger(), 
    "TF Anomaly Detector started (max_age=%.2fs, max_jump=%.2fm)",
    max_transform_age_, max_position_jump_);
}

void TFAnomalyDetector::check_transforms()
{
  // now() stands still when /clock stops, and no transform would age. The steady clock runs on.
  const int64_t now_ns = this->now().nanoseconds();
  if (now_ns != last_now_ns_) {
    last_now_ns_ = now_ns;
    last_clock_change_ = steady_clock_.now();
  }
  clock_stopped_ = (steady_clock_.now() - last_clock_change_).seconds() > max_transform_age_;

  // Monitor critical navigation transforms
  check_single_transform("map", "odom");
  check_single_transform("odom", "base_link");
  check_single_transform("map", "base_link");
}

// tf2 gives stamp 0 for a static chain, but also for a /tf broadcaster that forgets the stamp.
// Only the first has no age, so ask how each link was sent instead of testing for stamp 0.
bool TFAnomalyDetector::is_static_chain(
  const std::string & parent, const std::string & child) const
{
  std::string frame = child;
  while (frame != parent) {
    std::string up;
    if (static_frames_.count(frame) == 0 ||
      !tf_buffer_->_getParent(frame, tf2::TimePointZero, up))
    {
      return false;
    }
    frame = up;
  }
  return true;
}

void TFAnomalyDetector::warn_every_5s(
  const std::string & link, const std::string & fault, const std::string & text)
{
  const rclcpp::Time now = steady_clock_.now();
  const auto last = last_warn_.find(fault + link);
  if (last != last_warn_.end() && (now - last->second).seconds() < 5.0) {
    return;
  }
  last_warn_[fault + link] = now;
  RCLCPP_WARN(this->get_logger(), "%s: %s %s", fault.c_str(), link.c_str(), text.c_str());
}

void TFAnomalyDetector::check_single_transform(
  const std::string & parent, 
  const std::string & child)
{
  tf_explorer::msg::TFDiagnostics diag;
  diag.header.stamp = this->now();
  diag.parent_frame = parent;
  diag.child_frame = child;
  diag.max_allowed_age_seconds = max_transform_age_;
  diag.max_allowed_jump_meters = max_position_jump_;
  
  // Without a running clock every old transform looks fresh.
  const bool no_clock = !this->get_clock()->started();
  if (no_clock || clock_stopped_) {
    diag.is_healthy = false;
    diag.status_message = no_clock ?
      "NO CLOCK: use_sim_time is true but /clock has no message" :
      "CLOCK STOPPED: the time from /clock does not move";
    diag.transform_age_seconds = -1.0;
    RCLCPP_WARN_THROTTLE(this->get_logger(), steady_clock_, 5000, "%s", diag.status_message.c_str());
    diagnostics_pub_->publish(diag);
    return;
  }
  
  std::string key = parent + "_" + child;
  const std::string link = parent + "->" + child;
  
  try {
    // Lookup the transform
    auto transform = tf_buffer_->lookupTransform(parent, child, tf2::TimePointZero);
    
    // Check 1: Transform age (staleness); a static transform has none
    const bool is_static = is_static_chain(parent, child);
    double age = is_static ? 0.0 : (this->now() - transform.header.stamp).seconds();
    diag.transform_age_seconds = age;
    
    bool is_stale = (age > max_transform_age_);
    // Localisers stamp map -> odom a little ahead on purpose, so only a large lead is a fault.
    bool is_future = (age < -max_transform_age_);
    
    // Check 2: Position jump detection
    diag.jump_detected = false;
    diag.position_jump_meters = 0.0;
    
    if (previous_transforms_.count(key) > 0) {
      auto & prev = previous_transforms_[key];
      double dx = transform.transform.translation.x - prev.transform.translation.x;
      double dy = transform.transform.translation.y - prev.transform.translation.y;
      double dz = transform.transform.translation.z - prev.transform.translation.z;
      double jump = std::sqrt(dx*dx + dy*dy + dz*dz);
      
      diag.position_jump_meters = jump;
      diag.jump_detected = (jump > max_position_jump_);
      
      if (diag.jump_detected) {
        RCLCPP_WARN(this->get_logger(), 
          "JUMP DETECTED: %s->%s moved %.3fm (threshold: %.2fm)",
          parent.c_str(), child.c_str(), jump, max_position_jump_);
      }
    }
    
    // Store for next comparison
    previous_transforms_[key] = transform;
    
    // Set overall health
    diag.is_healthy = !is_stale && !is_future && !diag.jump_detected;
    
    if (is_stale) {
      diag.status_message = "STALE: Transform is " + std::to_string(age) + "s old";
      warn_every_5s(link, "STALE", "is " + std::to_string(age) + "s old");
    } else if (is_future) {
      diag.status_message = "FUTURE: Transform is " + std::to_string(-age) + "s ahead of now";
      warn_every_5s(link, "FUTURE", "is " + std::to_string(-age) + "s ahead of now");
    } else if (diag.jump_detected) {
      diag.status_message = "JUMP: Position jumped " + 
        std::to_string(diag.position_jump_meters) + "m";
    } else {
      diag.status_message = is_static ? "OK: static transform, no age" : "OK";
    }
    
  } catch (const tf2::TransformException & ex) {
    // Transform not available
    diag.is_healthy = false;
    diag.status_message = std::string("MISSING: ") + ex.what();
    diag.transform_age_seconds = -1.0;
    
    warn_every_5s(link, "MISSING", ex.what());
  }
  
  diagnostics_pub_->publish(diag);
}

}  // namespace tf_explorer

#ifndef TF_EXPLORER_NO_MAIN   // defined by the unit test build
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_explorer::TFAnomalyDetector>());
  rclcpp::shutdown();
  return 0;
}
#endif
