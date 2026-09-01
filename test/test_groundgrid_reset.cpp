#include <gtest/gtest.h>

#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "groundgrid/GroundGrid.h"

namespace
{

nav_msgs::msg::Odometry::SharedPtr odometry(double x, double y, double z)
{
  auto message = std::make_shared<nav_msgs::msg::Odometry>();
  message->header.frame_id = "odom";
  message->pose.pose.position.x = x;
  message->pose.pose.position.y = y;
  message->pose.pose.position.z = z;
  return message;
}

}  // namespace

TEST(GroundGridReset, ClearsAllLayersWithoutReplacingMap)
{
  groundgrid::GroundGrid grid;
  geometry_msgs::msg::TransformStamped transform;
  auto initial_odom = odometry(1.0, 2.0, 0.4);
  auto map = grid.update(initial_odom, transform);
  ASSERT_NE(map, nullptr);

  map->add("variance", 0.0);
  ASSERT_TRUE(map->exists("variance"));
  (*map)["points"].setConstant(7.0);
  (*map)["ground"].setConstant(4.0);
  (*map)["groundpatch"].setConstant(0.8);
  (*map)["variance"].setConstant(9.0);

  auto reset_odom = odometry(3.0, 4.0, 0.75);
  ASSERT_TRUE(grid.reset(reset_odom));

  auto same_map = grid.update(reset_odom, transform);
  EXPECT_EQ(map.get(), same_map.get());
  EXPECT_FLOAT_EQ((*map)["points"].maxCoeff(), 0.0F);
  EXPECT_FLOAT_EQ((*map)["variance"].maxCoeff(), 0.0F);
  EXPECT_FLOAT_EQ((*map)["ground"].minCoeff(), 0.75F);
  EXPECT_FLOAT_EQ((*map)["ground"].maxCoeff(), 0.75F);
  EXPECT_FLOAT_EQ((*map)["groundpatch"].minCoeff(), 0.0000001F);
  EXPECT_FLOAT_EQ((*map)["minGroundHeight"].minCoeff(), 100.0F);
  EXPECT_FLOAT_EQ((*map)["maxGroundHeight"].maxCoeff(), -100.0F);
  // GridMap aligns the rolling center to its 0.33 m cell lattice.
  EXPECT_NEAR(map->getPosition().x(), 3.0, grid.mResolution);
  EXPECT_NEAR(map->getPosition().y(), 4.0, grid.mResolution);
}

TEST(GroundGridReset, RefusesResetBeforeInitialization)
{
  groundgrid::GroundGrid grid;
  EXPECT_FALSE(grid.reset(odometry(0.0, 0.0, 0.0)));
}
