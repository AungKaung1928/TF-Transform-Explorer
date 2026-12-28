// KeepoutLayer::updateCosts on a bare Costmap2D (no node needed: the layer's defaults are
// zone x, y in [1.0, 2.0] m, enabled). The last test starts the layer with a node.
#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>

#include "tf_explorer/keepout_layer.hpp"

using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;

// A zone that only partly overlaps the costmap (e.g. a 3x3 m rolling local costmap) must
// still mark the overlapping cells. Map covers [0, 2.0) m, so the zone's max corner (2.0, 2.0)
// is just off the map.
TEST(KeepoutLayer, ZonePartlyOffMapIsStillDrawn)
{
  Costmap2D grid(20, 20, 0.1, 0.0, 0.0, FREE_SPACE);
  tf_explorer::KeepoutLayer layer;
  layer.updateCosts(grid, 0, 0, 20, 20);
  EXPECT_EQ(grid.getCost(15, 15), LETHAL_OBSTACLE);  // (1.55, 1.55) m, inside the zone
  EXPECT_EQ(grid.getCost(5, 5), FREE_SPACE);         // (0.55, 0.55) m, outside
}

// Nav2 passes the update window with exclusive upper bounds: cells at i == max_i or
// j == max_j belong to the next window and must not be written.
TEST(KeepoutLayer, StaysInsideTheUpdateWindow)
{
  Costmap2D grid(40, 40, 0.1, 0.0, 0.0, FREE_SPACE);  // [0, 4.0) m, zone fully inside
  tf_explorer::KeepoutLayer layer;
  layer.updateCosts(grid, 0, 0, 15, 15);
  EXPECT_EQ(grid.getCost(14, 14), LETHAL_OBSTACLE);
  EXPECT_EQ(grid.getCost(15, 14), FREE_SPACE);
  EXPECT_EQ(grid.getCost(14, 15), FREE_SPACE);
}

// A zone with no overlap must not be clamped onto the map edge.
TEST(KeepoutLayer, ZoneFullyOffMapDrawsNothing)
{
  Costmap2D grid(20, 20, 0.1, 3.0, 3.0, FREE_SPACE);  // [3.0, 5.0) m, zone is [1, 2] m
  tf_explorer::KeepoutLayer layer;
  layer.updateCosts(grid, 0, 0, 20, 20);
  for (unsigned int j = 0; j < 20; ++j) {
    for (unsigned int i = 0; i < 20; ++i) {
      ASSERT_EQ(grid.getCost(i, j), FREE_SPACE) << i << "," << j;
    }
  }
}

// The enabled flag must be the one Nav2 reads (Layer::isEnabled), not a private copy.
TEST(KeepoutLayer, EnabledByDefaultThroughTheBaseFlag)
{
  tf_explorer::KeepoutLayer layer;
  EXPECT_TRUE(layer.isEnabled());
}

// The planner and the controller wait for isCurrent(). The grid has no zone after start-up, after a
// resize (a new SLAM map) and after Nav2's clear_entirely service, until the next update draws it.
// That update must always end the wait, also for a zone that is off the map.
TEST(KeepoutLayer, IsCurrentOnlyWhileItsZoneIsInTheGrid)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("keepout_test");
    nav2_costmap_2d::LayeredCostmap layers("map", false, false);
    auto layer = std::make_shared<tf_explorer::KeepoutLayer>();
    layer->initialize(&layers, "keepout", nullptr, node, nullptr);
    layers.addPlugin(layer);
    EXPECT_FALSE(layers.isCurrent()) << "start-up";

    layers.resizeMap(40, 40, 0.1, 0.0, 0.0);        // [0, 4.0) m, zone inside
    layers.updateMap(0.5, 0.5, 0.0);
    EXPECT_TRUE(layers.isCurrent());
    EXPECT_EQ(layers.getCostmap()->getCost(15, 15), LETHAL_OBSTACLE);

    layers.resizeMap(20, 20, 0.1, 3.0, 3.0);        // [3.0, 5.0) m, zone off the map
    EXPECT_FALSE(layers.isCurrent()) << "resize";
    layers.updateMap(3.5, 3.5, 0.0);
    EXPECT_TRUE(layers.isCurrent()) << "a zone off the map must not block the planner";

    layer->reset();
    EXPECT_FALSE(layers.isCurrent()) << "clear_entirely";
    layers.updateMap(3.5, 3.5, 0.0);
    EXPECT_TRUE(layers.isCurrent());
  }
  rclcpp::shutdown();
}

// onInitialize refuses a zone that would mark nothing (zoneIsValid false -> invalid_argument).
TEST(KeepoutLayer, ZoneIsValidAcceptsTheDefaultZone)
{
  EXPECT_TRUE(tf_explorer::KeepoutLayer::zoneIsValid(1.0, 1.0, 2.0, 2.0));
}

TEST(KeepoutLayer, ZoneIsValidRefusesEmptyAndInvertedZones)
{
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(1.0, 1.0, 1.0, 2.0));  // zero width
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(1.0, 1.0, 2.0, 1.0));  // zero height
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(2.0, 1.0, 1.0, 2.0));  // x inverted
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(1.0, 2.0, 2.0, 1.0));  // y inverted
}

TEST(KeepoutLayer, ZoneIsValidRefusesNaN)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(nan, 1.0, 2.0, 2.0));
  EXPECT_FALSE(tf_explorer::KeepoutLayer::zoneIsValid(1.0, 1.0, 2.0, nan));
}

// Every layer widens the same window: the zone must be in it, and what another layer asked for must stay.
TEST(KeepoutLayer, WidensTheUpdateWindowAndNeverShrinksIt)
{
  tf_explorer::KeepoutLayer layer;   // zone [1, 2] m
  double min_x = 1.4, min_y = 1.5, max_x = 1.6, max_y = 1.7;
  layer.updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  EXPECT_EQ(min_x, 1.0);
  EXPECT_EQ(min_y, 1.0);
  EXPECT_EQ(max_x, 2.0);
  EXPECT_EQ(max_y, 2.0);
  min_x = -3.0, min_y = -4.0, max_x = 5.0, max_y = 6.0;
  layer.updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  EXPECT_EQ(min_x, -3.0);
  EXPECT_EQ(min_y, -4.0);
  EXPECT_EQ(max_x, 5.0);
  EXPECT_EQ(max_y, 6.0);
}

TEST(KeepoutLayer, DisabledDrawsNothingAndABadZoneStopsTheStart)
{
  rclcpp::init(0, nullptr);
  {
    nav2_costmap_2d::LayeredCostmap layers("map", false, false);
    auto off = std::make_shared<nav2_util::LifecycleNode>(
      "keepout_off", "", rclcpp::NodeOptions().parameter_overrides({{"keepout.enabled", false}}));
    tf_explorer::KeepoutLayer layer;
    layer.initialize(&layers, "keepout", nullptr, off, nullptr);
    Costmap2D grid(40, 40, 0.1, 0.0, 0.0, FREE_SPACE);
    layer.updateCosts(grid, 0, 0, 40, 40);
    EXPECT_EQ(grid.getCost(15, 15), FREE_SPACE);

    auto bad = std::make_shared<nav2_util::LifecycleNode>(
      "keepout_bad", "", rclcpp::NodeOptions().parameter_overrides({{"keepout.zone_min_x", 3.0}}));
    tf_explorer::KeepoutLayer inverted;   // x from 3.0 to 2.0 m
    EXPECT_THROW(
      inverted.initialize(&layers, "keepout", nullptr, bad, nullptr), std::invalid_argument);
  }
  rclcpp::shutdown();
}

// The zone comes from the params file at start-up. A later `ros2 param set` must fail, not be
// ignored, and a second configure of the costmap must not declare the parameters twice.
TEST(KeepoutLayer, ReadsItsParametersOnceAtStartUp)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>(
      "keepout_test", "", rclcpp::NodeOptions().parameter_overrides({{"keepout.zone_min_x", 1.5}}));
    nav2_costmap_2d::LayeredCostmap layers("map", false, false);
    tf_explorer::KeepoutLayer layer;
    layer.initialize(&layers, "keepout", nullptr, node, nullptr);
    EXPECT_NO_THROW(layer.initialize(&layers, "keepout", nullptr, node, nullptr));

    Costmap2D grid(40, 40, 0.1, 0.0, 0.0, FREE_SPACE);
    layer.updateCosts(grid, 0, 0, 40, 40);
    EXPECT_EQ(grid.getCost(12, 12), FREE_SPACE);        // (1.25, 1.25) m, left of zone_min_x
    EXPECT_EQ(grid.getCost(17, 12), LETHAL_OBSTACLE);   // (1.75, 1.25) m

    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("keepout.enabled", false)).successful);
    for (const char * name : {"zone_min_x", "zone_max_x", "zone_min_y", "zone_max_y"}) {
      const auto later = rclcpp::Parameter(std::string("keepout.") + name, 9.0);
      EXPECT_FALSE(node->set_parameter(later).successful) << name;
    }
  }
  rclcpp::shutdown();
}
