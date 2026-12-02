// KeepoutLayer::updateCosts on a bare Costmap2D (no node needed: the layer's defaults are
// zone x, y in [1.0, 2.0] m, enabled).
#include <gtest/gtest.h>

#include <limits>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>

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

// Nav2's clear_entirely service calls reset() on every layer; the planner and controller
// then wait for isCurrent(). A parameter-only layer must stay current.
TEST(KeepoutLayer, StaysCurrentAfterReset)
{
  tf_explorer::KeepoutLayer layer;
  layer.reset();
  EXPECT_TRUE(layer.isCurrent());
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
