// Copyright 2026. Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace ackermann_planner
{
// The supplied footprint already contains Nav2's configured padding. This is
// the filled-rectangle, half-cell interpolation check used by the offline audit.
// Only lethal/unknown cells are solid; inflation remains a soft preference.
inline bool sweptClear(
  const nav_msgs::msg::Path & path, const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, size_t * obstacle_index = nullptr)
{
  if (path.poses.empty() || footprint.size() < 3) {return false;}
  double xmin = std::numeric_limits<double>::infinity(), ymin = xmin;
  double xmax = -xmin, ymax = -xmin;
  for (const auto & p : footprint) {
    xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
  }
  const double res = map.getResolution(), margin = res / std::sqrt(2.0);
  xmin -= margin; xmax += margin; ymin -= margin; ymax += margin;
  const double radius = std::hypot(std::max(std::abs(xmin), std::abs(xmax)),
      std::max(std::abs(ymin), std::abs(ymax)));
  const int width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
  const double ox = map.getOriginX(), oy = map.getOriginY();
  const auto * costs = map.getCharMap();
  // createPlan holds the costmap mutex for this entire check. Nearby samples
  // usually overlap. Reuse an empty rectangle only inside this call; a new
  // plan starts with fresh bytes even when the map dimensions are unchanged.
  int cached_x0 = 0, cached_y0 = 0, cached_x1 = -1, cached_y1 = -1;
  bool cached_clear = false;
  constexpr int halo = 8;  // Extra cells to inspect, not a footprint margin.
  double px = 0, py = 0, pa = 0;
  bool first = true;
  for (size_t index = 0; index < path.poses.size(); ++index) {
    const auto & stamped = path.poses[index];
    const auto & p = stamped.pose.position;
    const auto & q = stamped.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) ||
      std::abs(norm - 1.0) > 0.01) {return false;}
    const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
    if (first) {px = p.x; py = p.y; pa = yaw; first = false;}
    const double dx = p.x-px, dy = p.y-py;
    const double da = std::atan2(std::sin(yaw-pa), std::cos(yaw-pa));
    const int steps = std::max({1, static_cast<int>(std::ceil(std::hypot(dx,dy)/(res/2))),
        static_cast<int>(std::ceil(std::abs(da)/0.1))});
    for (int i = 0; i <= steps; ++i) {
      const double f = static_cast<double>(i)/steps;
      const double x = px+f*dx, y = py+f*dy, a = pa+f*da;
      const int c0 = std::floor((x-radius-ox)/res);
      const int c1 = std::floor((x+radius-ox)/res);
      const int r0 = std::floor((y-radius-oy)/res);
      const int r1 = std::floor((y+radius-oy)/res);
      if (c0 < 0 || r0 < 0 || c1 >= width ||
        r1 >= height) {return false;}
      if (c0 < cached_x0 || r0 < cached_y0 || c1 > cached_x1 || r1 > cached_y1) {
        cached_x0 = std::max(0, c0 - halo);
        cached_y0 = std::max(0, r0 - halo);
        cached_x1 = c1 + std::min(halo, width - 1 - c1);
        cached_y1 = r1 + std::min(halo, height - 1 - r1);
        cached_clear = true;
        for (int row = cached_y0; row <= cached_y1 && cached_clear; ++row) {
          const auto * row_cost = costs + static_cast<std::size_t>(row) * width;
          cached_clear = std::none_of(row_cost + cached_x0, row_cost + cached_x1 + 1,
            [](unsigned char cost) {return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;});
        }
      }
      // A solid cell somewhere in the rectangle says nothing about this
      // pose. Keep the exact oriented, filled-footprint test in that case.
      if (cached_clear) {continue;}
      const double c = std::cos(a), s = std::sin(a);
      for (int row = r0; row <= r1; ++row) {
        const auto * row_cost = costs + static_cast<std::size_t>(row) * width;
        for (int col = c0; col <= c1; ++col) {
          if (row_cost[col] < nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
          const double wx = ox+(col+0.5)*res-x;
          const double wy = oy+(row+0.5)*res-y;
          const double bx = c*wx+s*wy, by = -s*wx+c*wy;
          if (bx >= xmin && bx <= xmax && by >= ymin && by <= ymax) {
            if (obstacle_index) {*obstacle_index = index;}
            return false;
          }
        }
      }
    }
    px = p.x; py = p.y; pa = yaw;
  }
  return true;
}
}  // namespace ackermann_planner
