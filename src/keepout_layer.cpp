#include "tf_explorer/keepout_layer.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <nav2_costmap_2d/costmap_math.hpp>
#include <stdexcept>
#include <string>

namespace tf_explorer
{

void KeepoutLayer::onInitialize()
{
  RCLCPP_INFO(logger_, "KeepoutLayer: Initializing...");

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("KeepoutLayer: the costmap node is gone");
  }
  // Read once below: refuse a later `ros2 param set` instead of ignoring it.
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  // The member initializers in the header are the defaults. Layer::declareParameter takes no
  // descriptor, so declare on the node; a second configure finds the parameter already there.
  const auto read = [&](const std::string & key, auto & value) {
      const std::string full_name = name_ + "." + key;
      if (!node->has_parameter(full_name)) {
        node->declare_parameter(full_name, rclcpp::ParameterValue(value), fixed);
      }
      node->get_parameter(full_name, value);
    };
  read("enabled", enabled_);
  read("zone_min_x", zone_min_x_);
  read("zone_max_x", zone_max_x_);
  read("zone_min_y", zone_min_y_);
  read("zone_max_y", zone_max_y_);

  // Inverted, empty or NaN zone would mark nothing and hide the config mistake.
  if (!zoneIsValid(zone_min_x_, zone_min_y_, zone_max_x_, zone_max_y_)) {
    throw std::invalid_argument(
            "KeepoutLayer: zone_min_x/y must be smaller than zone_max_x/y");
  }

  RCLCPP_INFO(logger_,
    "KeepoutLayer: zone=[%.1f,%.1f]->[%.1f,%.1f], enabled=%d",
    zone_min_x_, zone_min_y_, zone_max_x_, zone_max_y_, enabled_);

  current_ = false;   // until updateCosts() has drawn the zone
}

void KeepoutLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  *min_x = std::min(*min_x, zone_min_x_);
  *min_y = std::min(*min_y, zone_min_y_);
  *max_x = std::max(*max_x, zone_max_x_);
  *max_y = std::max(*max_y, zone_max_y_);
}

void KeepoutLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  // Set before the early return below: a zone off the map must not block the planner. Nobody
  // plans in between, the costmap is locked during the update.
  current_ = true;

  // Clip the zone to the map: a zone that only partly overlaps (e.g. a rolling local
  // costmap) must still be drawn, so do not drop it when a corner is off the map.
  // A zone with no overlap at all draws nothing (clamping would paint the map edge).
  const double ox = master_grid.getOriginX();
  const double oy = master_grid.getOriginY();
  if (zone_max_x_ < ox || zone_min_x_ >= ox + master_grid.getSizeInMetersX() ||
    zone_max_y_ < oy || zone_min_y_ >= oy + master_grid.getSizeInMetersY())
  {
    return;
  }
  int zone_min_i, zone_min_j, zone_max_i, zone_max_j;
  master_grid.worldToMapEnforceBounds(zone_min_x_, zone_min_y_, zone_min_i, zone_min_j);
  master_grid.worldToMapEnforceBounds(zone_max_x_, zone_max_y_, zone_max_i, zone_max_j);

  // Clamp to the update window; its upper bounds are exclusive.
  zone_min_i = std::max(zone_min_i, min_i);
  zone_min_j = std::max(zone_min_j, min_j);
  zone_max_i = std::min(zone_max_i, max_i - 1);
  zone_max_j = std::min(zone_max_j, max_j - 1);

  // Mark keepout zone as LETHAL
  for (int j = zone_min_j; j <= zone_max_j; j++) {
    for (int i = zone_min_i; i <= zone_max_i; i++) {
      master_grid.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
}

}  // namespace tf_explorer

PLUGINLIB_EXPORT_CLASS(tf_explorer::KeepoutLayer, nav2_costmap_2d::Layer)