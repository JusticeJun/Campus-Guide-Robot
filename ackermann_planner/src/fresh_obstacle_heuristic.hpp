// Copyright 2026. Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include "nav2_smac_planner/node_hybrid.hpp"

namespace ackermann_planner
{
// Rebuild Humble 1.1.20's initial obstacle heuristic in its existing storage.
// The caller owns the planner and costmap locks. Every input cell is read on
// every reset, including new lidar hits and obstacle clearing updates.
inline bool refreshObstacleHeuristic(
  const nav2_costmap_2d::Costmap2D & map, unsigned start_x, unsigned start_y,
  unsigned goal_x, unsigned goal_y)
{
  using nav2_smac_planner::NodeHybrid;
  const size_t width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
  const size_t columns = width / 2 + width % 2, rows = height / 2 + height % 2;
  auto * sampled = NodeHybrid::sampled_costmap;
  auto & lookup = NodeHybrid::obstacle_heuristic_lookup_table;
  auto & queue = NodeHybrid::obstacle_heuristic_queue;
  if (!sampled || start_x >= width || start_y >= height || goal_x >= width || goal_y >= height ||
    sampled->getSizeInCellsX() != columns || sampled->getSizeInCellsY() != rows ||
    sampled->getResolution() != static_cast<float>(2 * map.getResolution()) ||
    sampled->getOriginX() != map.getOriginX() || sampled->getOriginY() != map.getOriginY() ||
    rows > std::numeric_limits<unsigned>::max() / columns || lookup.size() != rows * columns)
  {
    return false;
  }

  // Humble computes the seed's squared distance in a signed int. Defer to
  // native behavior on maps outside that arithmetic range.
  const unsigned sampled_x = goal_x / 2, sampled_y = goal_y / 2;
  const double dx = static_cast<double>(sampled_x) - start_x;
  const double dy = static_cast<double>(sampled_y) - start_y;
  const double squared_distance = dx * dx + dy * dy;
  if (squared_distance > std::numeric_limits<int>::max()) {
    return false;
  }
  const auto * input = map.getCharMap();
  auto * output = sampled->getCharMap();
  for (size_t y = 0; y < height; y += 2) {
    const auto * top = input + y * width;
    const auto * bottom = y + 1 < height ? top + width : top;
    for (size_t x = 0; x + 1 < width; x += 2) {
      *output++ = std::min(std::min(top[x], top[x + 1]), std::min(bottom[x], bottom[x + 1]));
    }
    if (width % 2 != 0) {
      *output++ = std::min(top[width - 1], bottom[width - 1]);
    }
  }

  // Match NodeHybrid::resetObstacleHeuristic: the native initial priority
  // measures from the sampled goal to the full-resolution start indices.
  const auto goal = static_cast<unsigned>(sampled_y * columns + sampled_x);
  std::fill(lookup.begin(), lookup.end(), 0.0f);
  lookup[goal] = -0.00001f;
  queue.clear();
  queue.emplace_back(static_cast<float>(std::sqrt(squared_distance)), goal);
  return true;
}
}  // namespace ackermann_planner
