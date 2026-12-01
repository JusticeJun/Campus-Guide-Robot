#include "gtest/gtest.h"
#include "../src/guided_path.hpp"
#include "../src/leg_cache.hpp"

namespace
{
nav_msgs::msg::Path path(std::initializer_list<std::array<double,3>> positions)
{
  nav_msgs::msg::Path result;
  for (const auto & xyz : positions) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = xyz[0]; p.pose.position.y = xyz[1];
    p.pose.orientation.z = std::sin(xyz[2]/2); p.pose.orientation.w = std::cos(xyz[2]/2);
    result.poses.push_back(p);
  }
  return result;
}
std::vector<geometry_msgs::msg::Point> body()
{
  std::vector<geometry_msgs::msg::Point> result;
  for (auto xy : {std::array<double,2>{.61,.335}, {.61,-.335}, {-.27,-.335}, {-.27,.335}}) {
    geometry_msgs::msg::Point p; p.x = xy[0]; p.y = xy[1]; result.push_back(p);
  }
  return result;
}
TEST(LegCache, PreservesNativeGeometryAndInvalidatesOnAnyMapChange)
{
  nav2_costmap_2d::Costmap2D map(160,160,.05,0,0,0);
  auto leg = path({{1,2,0},{2,2,0},{3,2,0}});
  auto a = leg.poses.front(), b = leg.poses.back();
  auto footprint = body();
  ackermann_planner::LegCache cache;
  EXPECT_TRUE(cache.lookup(a,b,map,footprint).poses.empty());
  cache.remember(a,b,leg);
  EXPECT_EQ(cache.lookup(a,b,map,footprint),leg);
  auto rotated = b; rotated.pose.orientation = path({{3,2,1}}).poses[0].pose.orientation;
  EXPECT_TRUE(cache.lookup(a,rotated,map,footprint).poses.empty());
  map.setCost(125,125,1);  // Even a distant soft-cost change can open a better alternative.
  EXPECT_TRUE(cache.lookup(a,b,map,footprint).poses.empty());
  cache.remember(a,b,leg);
  EXPECT_EQ(cache.lookup(a,b,map,footprint),leg);
  footprint[0].x += .05;
  EXPECT_TRUE(cache.lookup(a,b,map,footprint).poses.empty());
  map.setCost(40,40,254);
  EXPECT_TRUE(cache.lookup(a,b,map,footprint).poses.empty());
  cache.remember(a,b,leg);
  EXPECT_TRUE(cache.lookup(a,b,map,footprint).poses.empty());
}

TEST(SweptFootprint, RejectsObstacleBetweenSparseWaypoints)
{
  nav2_costmap_2d::Costmap2D map(200,200,.05,0,0,0);
  const auto p = path({{2,5,0},{8,5,0}});
  EXPECT_TRUE(ackermann_planner::sweptClear(p,map,body()));
  map.setCost(100,100,254);
  EXPECT_FALSE(ackermann_planner::sweptClear(p,map,body()));
}
TEST(SweptFootprint, DetoursAroundEdgeContactButRejectsBlockedCorridor)
{
  nav2_costmap_2d::Costmap2D map(240,200,.05,0,0,0);
  nav_msgs::msg::Path original;
  for (int i = 0; i <= 80; ++i) {
    original.poses.push_back(path({{2.0 + i * .1, 5., 0.}}).poses.front());
  }
  map.setCost(116,106,254);
  auto candidate = original;
  size_t contact = 0;
  ASSERT_FALSE(ackermann_planner::sweptClear(candidate,map,body(),&contact));
  ASSERT_TRUE(ackermann_planner::detourAroundContact(candidate,contact,map,body(),2.0));
  EXPECT_TRUE(ackermann_planner::sweptClear(candidate,map,body()));
  EXPECT_EQ(candidate.poses.front(), original.poses.front());
  EXPECT_EQ(candidate.poses.back(), original.poses.back());
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {map.setCost(116,y,254);}
  candidate = original;
  ASSERT_FALSE(ackermann_planner::sweptClear(candidate,map,body(),&contact));
  EXPECT_FALSE(ackermann_planner::detourAroundContact(candidate,contact,map,body(),2.0));
  EXPECT_EQ(candidate, original);
}
TEST(SweptFootprint, RejectsFilledInteriorUnknownAndMapEdges)
{
  nav2_costmap_2d::Costmap2D map(200,200,.05,0,0,0);
  const auto p = path({{5,5,0}});
  map.setCost(100,100,255);
  EXPECT_FALSE(ackermann_planner::sweptClear(p,map,body()));
  map.setCost(100,100,200);  // Inflation is soft, not another padded wall.
  EXPECT_TRUE(ackermann_planner::sweptClear(p,map,body()));
  EXPECT_FALSE(ackermann_planner::sweptClear(path({{.1,5,0}}),map,body()));
}
TEST(SweptFootprint, KeepsAsymmetricFrontAndChecksInterpolatedYaw)
{
  nav2_costmap_2d::Costmap2D map(200,200,.05,0,0,0);
  map.setCost(111,100,254);
  EXPECT_FALSE(ackermann_planner::sweptClear(path({{5,5,0}}),map,body()));
  EXPECT_TRUE(ackermann_planner::sweptClear(path({{5,5,M_PI}}),map,body()));
  map.setCost(111,100,0); map.setCost(109,109,254);
  EXPECT_TRUE(ackermann_planner::sweptClear(path({{5,5,0}}),map,body()));
  EXPECT_TRUE(ackermann_planner::sweptClear(path({{5,5,M_PI/2}}),map,body()));
  EXPECT_FALSE(ackermann_planner::sweptClear(path({{5,5,0},{5,5,M_PI/2}}),map,body()));
}
TEST(SweptFootprint, RejectsInvalidPose)
{
  nav2_costmap_2d::Costmap2D map(200,200,.05,0,0,0);
  auto p = path({{5,5,0}}); p.poses[0].pose.orientation.w = 0;
  EXPECT_FALSE(ackermann_planner::sweptClear(p,map,body()));
}
TEST(SweptFootprint, ChecksOnlyFootprintInsideMixedCostRegionAndRefreshesForEachPlan)
{
  nav2_costmap_2d::Costmap2D map(120,90,.05,-1.5,-.75,0);
  const auto route = path({{0,1,0},{2,1,0}});
  map.setCost(60,45,nav2_costmap_2d::NO_INFORMATION);  // Above the swept body.
  EXPECT_TRUE(ackermann_planner::sweptClear(route,map,body()));
  map.setCost(60,35,nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_TRUE(ackermann_planner::sweptClear(route,map,body()));
  map.setCost(60,35,nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(ackermann_planner::sweptClear(route,map,body()));
}
}
