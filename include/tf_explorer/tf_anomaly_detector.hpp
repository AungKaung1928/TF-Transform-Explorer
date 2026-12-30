#ifndef TF_EXPLORER__TF_ANOMALY_DETECTOR_HPP_
#define TF_EXPLORER__TF_ANOMALY_DETECTOR_HPP_

#include <map>
#include <set>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include "tf_explorer/msg/tf_diagnostics.hpp"

namespace tf_explorer
{

/**
 * TF Anomaly Detector - Monitors TF tree for common problems:
 * 1. Stale transforms (too old, or stamped in the future)
 * 2. Position jumps (sudden large movements)
 * 3. Missing frames (transform lookup failures)
 * 4. No running clock (use_sim_time without /clock, or /clock stopped)
 * 
 * This demonstrates CUSTOM NODE + CUSTOM MESSAGE creation
 */
class TFAnomalyDetector : public rclcpp::Node
{
public:
  explicit TFAnomalyDetector(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void check_transforms();
  void check_single_transform(const std::string & parent, const std::string & child);
  void warn_every_5s(const std::string & link, const std::string & fault, const std::string & text);
  bool is_static_chain(const std::string & parent, const std::string & child) const;
  
  // TF infrastructure
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  // Child frames seen on /tf_static
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_sub_;
  std::set<std::string> static_frames_;
  
  // Timer for periodic checks
  rclcpp::TimerBase::SharedPtr timer_;
  
  // Has now() moved since the last check? Measured against a clock that never stops.
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Time last_clock_change_{0, 0, RCL_STEADY_TIME};
  int64_t last_now_ns_{-1};
  bool clock_stopped_{false};
  
  // Publisher for our CUSTOM message type
  rclcpp::Publisher<tf_explorer::msg::TFDiagnostics>::SharedPtr diagnostics_pub_;
  
  // Store previous transforms to detect jumps
  std::map<std::string, geometry_msgs::msg::TransformStamped> previous_transforms_;
  
  // Last log line per link and fault. RCLCPP_WARN_THROTTLE has one timer per code line, so the
  // first unhealthy link would hide the others.
  std::map<std::string, rclcpp::Time> last_warn_;
  
  // Thresholds
  double max_transform_age_{1.0};      // seconds
  double max_position_jump_{0.5};       // meters (detect teleportation/localization jumps)
};

}  // namespace tf_explorer

#endif  // TF_EXPLORER__TF_ANOMALY_DETECTOR_HPP_