// Copyright 2026. Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <vector>
#include "gtest/gtest.h"
#include "../src/fresh_obstacle_heuristic.hpp"

namespace
{
using nav2_costmap_2d::Costmap2D;
using nav2_smac_planner::NodeHybrid;
using ackermann_planner::refreshObstacleHeuristic;

// Compare to the linked Nav2 implementation, including its native queue priority.
// Exercise a used search state: getObstacleHeuristic mutates costs and expands the queue.
void compareReset(Costmap2D & map, unsigned sx, unsigned sy, unsigned gx, unsigned gy)
{
  NodeHybrid::resetObstacleHeuristic(&map, sx, sy, gx, gy);
  const auto & sampled = *NodeHybrid::sampled_costmap;
  const size_t count = sampled.getSizeInCellsX() * sampled.getSizeInCellsY();
  const std::vector<unsigned char> cells(sampled.getCharMap(), sampled.getCharMap() + count);
  const auto lookup = NodeHybrid::obstacle_heuristic_lookup_table;
  const auto queue = NodeHybrid::obstacle_heuristic_queue;
  const NodeHybrid::Coordinates start(sx, sy, 0), goal(gx, gy, 0);
  const float heuristic = NodeHybrid::getObstacleHeuristic(start, goal, 4.0);
  const auto expanded_lookup = NodeHybrid::obstacle_heuristic_lookup_table;
  const auto expanded_queue = NodeHybrid::obstacle_heuristic_queue;

  // Corrupt every output byte; a reset must use the updated source costmap.
  std::fill_n(sampled.getCharMap(), count, 173);
  ASSERT_TRUE(refreshObstacleHeuristic(map, sx, sy, gx, gy))
    << map.getSizeInCellsX() << 'x' << map.getSizeInCellsY() << " at "
    << map.getResolution() << " sampled as " << sampled.getSizeInCellsX() << 'x'
    << sampled.getSizeInCellsY() << " at " << sampled.getResolution();
  EXPECT_DOUBLE_EQ(sampled.getResolution(), static_cast<float>(map.getResolution() * 2));
  EXPECT_DOUBLE_EQ(sampled.getOriginX(), map.getOriginX());
  EXPECT_DOUBLE_EQ(sampled.getOriginY(), map.getOriginY());
  EXPECT_TRUE(std::equal(cells.begin(), cells.end(), sampled.getCharMap()));
  EXPECT_EQ(lookup, NodeHybrid::obstacle_heuristic_lookup_table);
  EXPECT_EQ(queue, NodeHybrid::obstacle_heuristic_queue);
  EXPECT_EQ(heuristic, NodeHybrid::getObstacleHeuristic(start, goal, 4.0));
  EXPECT_EQ(expanded_lookup, NodeHybrid::obstacle_heuristic_lookup_table);
  EXPECT_EQ(expanded_queue, NodeHybrid::obstacle_heuristic_queue);
}

TEST(FreshObstacleHeuristic, MatchesNativeMapSeedAndExpansionAfterEveryChange)
{
  for (unsigned width : {32u, 33u}) {
    for (unsigned height : {26u, 27u}) {
      Costmap2D map(width, height, 0.05, -2.175, 3.825, 0);
      for (unsigned cycle = 0; cycle < 4; ++cycle) {
        for (unsigned y = 0; y < height; ++y) {
          for (unsigned x = 0; x < width; ++x) {
            // Exercise all 256 cost values, disjoint hits and clearing.
            map.setCost(x, y, static_cast<unsigned char>(x + width * y + 73 * cycle));
          }
        }
        compareReset(map, cycle == 0 ? 0u : width - 3, height/2, width - 1, height - 1);
        compareReset(map, 4, 2, 0, 0);
      }
    }
  }
}

TEST(FreshObstacleHeuristic, RequiresNativeStorageForChangedGeometry)
{
  Costmap2D old(10, 10, 0.05, -1., 2., 0);
  NodeHybrid::resetObstacleHeuristic(&old, 0, 0, 6, 6);
  auto * saved = NodeHybrid::sampled_costmap;
  NodeHybrid::sampled_costmap = nullptr;
  EXPECT_FALSE(refreshObstacleHeuristic(old, 0, 0, 6, 6));
  NodeHybrid::sampled_costmap = saved;
  Costmap2D resized(12, 10, 0.05, -1., 2., 0);
  Costmap2D shifted(10, 10, 0.05, -2., 2., 0);
  Costmap2D resolution(10, 10, 0.10, -1., 2., 0);
  EXPECT_FALSE(refreshObstacleHeuristic(resized, 0, 0, 6, 6));
  EXPECT_FALSE(refreshObstacleHeuristic(shifted, 0, 0, 6, 6));
  EXPECT_FALSE(refreshObstacleHeuristic(resolution, 0, 0, 6, 6));
  EXPECT_FALSE(refreshObstacleHeuristic(old, 10, 0, 6, 6));
  EXPECT_FALSE(refreshObstacleHeuristic(old, 0, 0, 6, 10));
  compareReset(shifted, 0, 0, 6, 6);
  compareReset(resized, 0, 0, 6, 6);
  compareReset(resolution, 0, 0, 6, 6);

  // Humble computes its initial seed distance with signed integer squares.
  Costmap2D long_map(65537, 3, 0.05, 0., 0., 0);
  NodeHybrid::resetObstacleHeuristic(&long_map, 4, 0, 6, 0);
  const auto previous_queue = NodeHybrid::obstacle_heuristic_queue;
  EXPECT_FALSE(refreshObstacleHeuristic(long_map, 65000, 0, 6, 0));
  EXPECT_EQ(previous_queue, NodeHybrid::obstacle_heuristic_queue);
}
}  // namespace
