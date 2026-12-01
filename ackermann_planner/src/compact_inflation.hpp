#pragma once

#include <vector>
#include "nav2_costmap_2d/inflation_layer.hpp"

namespace ackermann_planner
{
// Keep Humble's exact inflation calculation. Its initial campus-wide update
// leaves large, empty CellData vectors allocated for the lifetime of the node.
// Subsequent lidar updates cover only a small rectangle and need no such cache.
class CompactInflation : public nav2_costmap_2d::InflationLayer
{
public:
  void updateCosts(nav2_costmap_2d::Costmap2D & grid,
    int min_i, int min_j, int max_i, int max_j) override
  {
    std::lock_guard<mutex_t> lock(*getMutex());
    InflationLayer::updateCosts(grid, min_i, min_j, max_i, max_j);
    for (auto & bin : inflation_cells_) {
      if (bin.empty() && bin.capacity() > 65536) {
        std::vector<nav2_costmap_2d::CellData>().swap(bin);
        bin.reserve(200);  // Same small working reserve as upstream Humble.
      }
    }
  }
};
}  // namespace ackermann_planner
