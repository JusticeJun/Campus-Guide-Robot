// Copyright 2026. Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstdint>
#include <queue>
#include <unordered_map>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/DubinsStateSpace.h>
#include "swept_footprint.hpp"

namespace ackermann_planner
{
inline geometry_msgs::msg::PoseStamped forwardPose(
  const geometry_msgs::msg::PoseStamped & reference, double x, double y, double yaw)
{
  auto pose = reference;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.x = pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = std::sin(yaw / 2);
  pose.pose.orientation.w = std::cos(yaw / 2);
  return pose;
}

inline bool startsForward(
  const geometry_msgs::msg::PoseStamped & from, const geometry_msgs::msg::PoseStamped & to)
{
  const double yaw = tf2::getYaw(from.pose.orientation);
  return (to.pose.position.x - from.pose.position.x) * std::cos(yaw) +
         (to.pose.position.y - from.pose.position.y) * std::sin(yaw) > 1e-6;
}

// Use the same distance weights as the navigation behavior tree.
inline double travelCost(const nav_msgs::msg::Path & path, size_t end)
{
  double cost = 0.0;
  int previous = 0;
  for (size_t i = 1; i < end; ++i) {
    const auto & a = path.poses[i - 1];
    const auto & b = path.poses[i];
    const double length = std::hypot(b.pose.position.x - a.pose.position.x,
      b.pose.position.y - a.pose.position.y);
    if (length < 1e-5) {continue;}
    const int direction = startsForward(a, b) ? 1 : -1;
    cost += length * (direction == 1 ? 1.0 : 2.0);
    if (previous != 0 && previous != direction) {cost += 1.0;}
    previous = direction;
  }
  return cost;
}

// Search a bounded, forward-only prefix when the corridor initially backs up.
// Join the existing route at its exact pose, facing in the same travel direction.
inline void preferForwardStart(
  nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & start,
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, double turning_radius)
{
  constexpr double join_distance = 10.0;
  constexpr double max_detour = 3.0;
  constexpr double step = 0.34;
  constexpr int max_expanded = 3000;
  if (path.poses.size() < 3 || startsForward(path.poses[0], path.poses[1])) {return;}
  double travelled = 0.0;
  size_t join = 1;
  for (; join + 1 < path.poses.size(); ++join) {
    const auto & a = path.poses[join - 1].pose.position;
    const auto & b = path.poses[join].pose.position;
    const bool forward = startsForward(path.poses[join - 1], path.poses[join]);
    travelled += std::hypot(b.x - a.x, b.y - a.y);
    if (travelled >= join_distance && forward &&
      startsForward(path.poses[join], path.poses[join + 1])) {break;}
  }
  if (join + 1 >= path.poses.size() || travelled > join_distance + 2.) {return;}
  const auto & target = path.poses[join];
  const double max_length = std::min(travelled + max_detour, travelCost(path, join + 1));
  using Space = ompl::base::DubinsStateSpace;
  auto space = std::make_shared<Space>(turning_radius);
  ompl::base::ScopedState<Space> from(space), to(space), sample(space);
  to->setXY(target.pose.position.x, target.pose.position.y);
  to->setYaw(tf2::getYaw(target.pose.orientation));

  struct Node
  {
    double x, y, yaw, length;
    size_t parent;
    double turn;
  };
  auto key = [&](const Node & node) {
      // Within max_length of start, these local bins fit in 16 bits each.
      constexpr double xy_bin = 0.15;
      constexpr double yaw_bin = M_PI / 36.;
      const auto x = static_cast<uint16_t>(std::lround((node.x - start.pose.position.x) / xy_bin));
      const auto y = static_cast<uint16_t>(std::lround((node.y - start.pose.position.y) / xy_bin));
      const auto yaw = static_cast<uint16_t>(std::lround(node.yaw / yaw_bin));
      return (static_cast<uint64_t>(x) << 32) | (static_cast<uint64_t>(y) << 16) | yaw;
    };
  auto advance = [](const Node & node, double distance, double turn) {
      const double yaw = node.yaw + distance * turn;
      const double scale = turn == 0.0 ? distance : 2.0 * std::sin(distance * turn / 2) / turn;
      return Node{node.x + scale * std::cos((node.yaw + yaw) / 2),
        node.y + scale * std::sin((node.yaw + yaw) / 2),
        std::atan2(std::sin(yaw), std::cos(yaw)), node.length + distance, 0, turn};
    };
  auto heuristic = [&](const Node & node) {
      return std::hypot(node.x - target.pose.position.x, node.y - target.pose.position.y);
    };
  auto pose = [&](const Node & node) {return forwardPose(start, node.x, node.y, node.yaw);};
  std::vector<Node> nodes{{start.pose.position.x, start.pose.position.y,
    tf2::getYaw(start.pose.orientation), 0., 0, 0.}};
  std::unordered_map<uint64_t, size_t> best{{key(nodes[0]), 0}};
  using QueueEntry = std::pair<double, size_t>;
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue;
  queue.emplace(heuristic(nodes[0]), 0);
  nav_msgs::msg::Path segment;
  segment.header = path.header;
  int expanded = 0;
  while (!queue.empty() && expanded < max_expanded) {
    const size_t index = queue.top().second;
    queue.pop();
    const Node node = nodes[index];
    if (best.at(key(node)) != index) {continue;}
    ++expanded;

    if (index == 0 || heuristic(node) <= 2.0) {
      from->setXY(node.x, node.y);
      from->setYaw(node.yaw);
      auto curve = space->dubins(from.get(), to.get());
      const double length = curve.length() * turning_radius;
      if (node.length + length <= max_length) {
        segment.poses.assign(1, pose(node));
        const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.1)));
        for (int i = 1; i < steps; ++i) {
          bool initialize = false;
          space->interpolate(from.get(), to.get(), static_cast<double>(i) / steps,
            initialize, curve, sample.get());
          segment.poses.push_back(forwardPose(start, sample->getX(), sample->getY(), sample->getYaw()));
        }
        segment.poses.push_back(target);
        if (sweptClear(segment, map, footprint)) {
          nav_msgs::msg::Path candidate;
          candidate.header = path.header;
          for (size_t cursor = index; cursor != 0; cursor = nodes[cursor].parent) {
            const auto & end = nodes[cursor];
            candidate.poses.push_back(pose(advance(nodes[end.parent], step / 2, end.turn)));
            candidate.poses.push_back(pose(nodes[end.parent]));
          }
          std::reverse(candidate.poses.begin(), candidate.poses.end());
          candidate.poses.insert(candidate.poses.end(), segment.poses.begin(), segment.poses.end());
          candidate.poses.insert(candidate.poses.end(), path.poses.begin() + join + 1, path.poses.end());
          if (sweptClear(candidate, map, footprint)) {path = std::move(candidate); return;}
        }
      }
    }
    for (double steering : {0., -0.5, 0.5, -1., 1.}) {
      const double turn = steering / turning_radius;
      Node next = advance(node, step, turn);
      if (next.length + heuristic(next) > max_length) {continue;}
      const auto next_key = key(next);
      const auto prior = best.find(next_key);
      if (prior != best.end() && nodes[prior->second].length <= next.length + 1e-8) {continue;}
      segment.poses = {pose(node), pose(advance(node, step / 2, turn)), pose(next)};
      if (!sweptClear(segment, map, footprint)) {continue;}
      next.parent = index;
      best[next_key] = nodes.size();
      queue.emplace(next.length + 1.3 * heuristic(next), nodes.size());
      nodes.push_back(next);
    }
  }
}
}  // namespace ackermann_planner
