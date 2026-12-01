// Copyright 2026. Licensed under the Apache License, Version 2.0.
#pragma once
#include <cstring>
#include <deque>
#include "swept_footprint.hpp"

namespace ackermann_planner
{
// Reuse successful primary searches only under identical planning inputs.
// The caller holds the costmap mutex through lookup, search and remember.
class LegCache
{
public:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Path = nav_msgs::msg::Path;
  using Map = nav2_costmap_2d::Costmap2D;
  using Footprint = std::vector<geometry_msgs::msg::Point>;

  Path lookup(const Pose & start, const Pose & goal, const Map & map, const Footprint & footprint)
  {
    const size_t width = map.getSizeInCellsX();
    const size_t count = width * map.getSizeInCellsY();
    if (count > 32u * 1024u * 1024u || count == 0) {
      entries_.clear();
      cells_.clear();
      return Path{};
    }
    if (width != width_ || count != cells_.size() || map.getResolution() != resolution_ ||
      map.getOriginX() != origin_x_ || map.getOriginY() != origin_y_ || footprint != footprint_ ||
      std::memcmp(map.getCharMap(), cells_.data(), count) != 0) {
      entries_.clear();
      cells_.assign(map.getCharMap(), map.getCharMap() + count);
      width_ = width;
      resolution_ = map.getResolution();
      origin_x_ = map.getOriginX();
      origin_y_ = map.getOriginY();
      footprint_ = footprint;
      return Path{};
    }
    for (const auto & e : entries_) {
      if (start.pose == e.start.pose && goal.pose == e.goal.pose &&
        start.header.frame_id == e.start.header.frame_id && goal.header.frame_id == e.goal.header.frame_id &&
        sweptClear(e.path, map, footprint)) {return e.path;}
    }
    return Path{};
  }

  void remember(const Pose & start, const Pose & goal, const Path & path)
  {
    if (cells_.empty() || path.poses.size() < 2 || path.poses.size() > 512) {return;}
    if (entries_.size() >= 64) {entries_.pop_front();}
    entries_.push_back({start, goal, path});
  }

private:
  struct Entry {Pose start, goal; Path path;};
  std::deque<Entry> entries_;
  std::vector<unsigned char> cells_;
  size_t width_{0};
  double resolution_{0.}, origin_x_{0.}, origin_y_{0.};
  Footprint footprint_;
};
}  // namespace ackermann_planner
