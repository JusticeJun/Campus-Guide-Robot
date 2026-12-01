// Copyright 2026. Licensed under the Apache License, Version 2.0.
#pragma once
#include <queue>
#include <opencv2/imgproc.hpp>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/ReedsSheppStateSpace.h>
#include "forward_departure.hpp"

namespace ackermann_planner
{
// Repair a forward segment that grazes an obstacle. Join at the original
// endpoint poses with tangent-continuous, minimum-radius Dubins curves.
inline bool detourAroundContact(
  nav_msgs::msg::Path & path, size_t contact, const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, double radius)
{
  if (contact == 0 || contact + 1 >= path.poses.size()) {return false;}
  using Space = ompl::base::DubinsStateSpace;
  auto space = std::make_shared<Space>(radius);
  ompl::base::ScopedState<Space> from(space), to(space), sample(space);
  const auto & poses = path.poses;
  auto append = [&](nav_msgs::msg::Path & segment, const auto & target, double limit) {
      const auto start = segment.poses.back();
      from->setXY(start.pose.position.x, start.pose.position.y);
      from->setYaw(tf2::getYaw(start.pose.orientation));
      to->setXY(target.pose.position.x, target.pose.position.y);
      to->setYaw(tf2::getYaw(target.pose.orientation));
      auto curve = space->dubins(from.get(), to.get());
      const double distance = curve.length() * radius;
      if (!std::isfinite(distance) || distance > limit) {return false;}
      const int steps = std::max(1, static_cast<int>(std::ceil(distance / 0.05)));
      for (int i = 1; i < steps; ++i) {
        bool initialize = false;
        space->interpolate(from.get(), to.get(), double(i) / steps, initialize, curve, sample.get());
        segment.poses.push_back(forwardPose(start, sample->getX(), sample->getY(), sample->getYaw()));
      }
      segment.poses.push_back(target);
      return true;
    };
  auto separation = [&](size_t a, size_t b) {
      return std::hypot(poses[a].pose.position.x - poses[b].pose.position.x,
                        poses[a].pose.position.y - poses[b].pose.position.y);
    };
  const auto & mid = poses[contact];
  const double yaw = tf2::getYaw(mid.pose.orientation);
  for (double span : {2.0, 4.0}) {
    size_t first = contact, last = contact;
    double before = 0.0, after = 0.0;
    while (first > 0 && before < span && startsForward(poses[first-1], poses[first])) {
      before += separation(first-1, first);
      --first;
    }
    while (last+1 < poses.size() && after < span && startsForward(poses[last], poses[last+1])) {
      after += separation(last, last+1);
      ++last;
    }
    if (before < radius/2 || after < radius/2) {continue;}
    for (double shift : {0.20, -0.20, 0.45, -0.45, 0.75, -0.75}) {
      const auto via = forwardPose(mid, mid.pose.position.x - shift * std::sin(yaw),
        mid.pose.position.y + shift * std::cos(yaw), yaw);
      nav_msgs::msg::Path segment;
      segment.poses.push_back(poses[first]);
      if (!append(segment, via, before + 0.6) || !append(segment, poses[last], after + 0.6) ||
        !sweptClear(segment, map, footprint)) {continue;}
      nav_msgs::msg::Path candidate = path;
      auto at = candidate.poses.erase(candidate.poses.begin()+first, candidate.poses.begin()+last+1);
      candidate.poses.insert(at, segment.poses.begin(), segment.poses.end());
      if (sweptClear(candidate, map, footprint)) {
        path = std::move(candidate);
        return true;
      }
    }
  }
  return false;
}

// Replace tiny gear changes with a forward connection between nearby poses.
// Keep reversing where the forward connection would cut into an obstacle.
inline void smoothShortReverse(
  nav_msgs::msg::Path & path, const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, double turning_radius)
{
  const auto gap = [](const auto & a, const auto & b) {
      return std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y);
    };
  using Space = ompl::base::DubinsStateSpace;
  auto space = std::make_shared<Space>(turning_radius);
  ompl::base::ScopedState<Space> from(space), to(space), sample(space);
  size_t reverse_begin = 0;
  while (reverse_begin + 1 < path.poses.size()) {
    const auto & poses = path.poses;
    if (startsForward(poses[reverse_begin], poses[reverse_begin + 1])) {
      ++reverse_begin;
      continue;
    }
    size_t reverse_end = reverse_begin;
    double travelled = 0.0;
    while (reverse_end + 1 < poses.size() && !startsForward(poses[reverse_end], poses[reverse_end + 1])) {
      travelled += gap(poses[reverse_end], poses[reverse_end + 1]);
      ++reverse_end;
    }
    if (reverse_begin == 0 || reverse_end + 1 >= poses.size() || travelled > 0.1) {
      reverse_begin = reverse_end;
      continue;
    }
    size_t first = reverse_begin, last = reverse_end;
    double before = 0.0, after = 0.0;
    constexpr double transition_context = 1.5;
    while (first > 0 && before < transition_context && startsForward(poses[first - 1], poses[first])) {
      before += gap(poses[first - 1], poses[first]);
      --first;
    }
    while (last + 1 < poses.size() && after < transition_context &&
      startsForward(poses[last], poses[last + 1]))
    {
      after += gap(poses[last], poses[last + 1]);
      ++last;
    }
    from->setXY(poses[first].pose.position.x, poses[first].pose.position.y);
    from->setYaw(tf2::getYaw(poses[first].pose.orientation));
    to->setXY(poses[last].pose.position.x, poses[last].pose.position.y);
    to->setYaw(tf2::getYaw(poses[last].pose.orientation));
    auto curve = space->dubins(from.get(), to.get());
    const double length = curve.length() * turning_radius;
    if (length > before + travelled + after + 0.3) {
      reverse_begin = reverse_end;
      continue;
    }
    nav_msgs::msg::Path segment;
    segment.poses.push_back(poses[first]);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.08)));
    for (int i = 1; i < steps; ++i) {
      bool initialize = false;
      space->interpolate(from.get(), to.get(), static_cast<double>(i) / steps,
        initialize, curve, sample.get());
      segment.poses.push_back(forwardPose(poses[first], sample->getX(), sample->getY(), sample->getYaw()));
    }
    segment.poses.push_back(poses[last]);
    if (sweptClear(segment, map, footprint)) {
      auto begin = path.poses.erase(path.poses.begin() + first, path.poses.begin() + last + 1);
      path.poses.insert(begin, segment.poses.begin(), segment.poses.end());
      reverse_begin = first + segment.poses.size() - 1;
    } else {
      reverse_begin = reverse_end;
    }
  }
}

// Find a coarse corridor. Only an exact, swept-checked Reeds-Shepp path
// through this corridor can be returned to the controller.
inline nav_msgs::msg::Path guidedPath(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  const nav2_costmap_2d::Costmap2D & map, const std::vector<geometry_msgs::msg::Point> & footprint,
  double turning_radius)
{
  const double res = map.getResolution();
  const int stride = std::max(1, static_cast<int>(std::round(.25 / res)));
  const int w = (map.getSizeInCellsX()+stride-1)/stride;
  const int h = (map.getSizeInCellsY()+stride-1)/stride;
  auto index = [&](const auto & p) {
    unsigned int x, y;
    if (!map.worldToMap(p.pose.position.x, p.pose.position.y, x, y)) {return -1;}
    return static_cast<int>(y / stride) * w + static_cast<int>(x / stride);
  };
  const int first = index(start), last = index(goal);
  if (first < 0 || last < 0 || first == last) {return nav_msgs::msg::Path();}
  cv::Mat free(h,w,CV_8U,cv::Scalar(1));
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    auto * row = free.ptr<uchar>(y / stride);
    const auto * costs = map.getCharMap() + static_cast<size_t>(y) * map.getSizeInCellsX();
    for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
      if (costs[x] >= nav2_costmap_2d::LETHAL_OBSTACLE) {row[x / stride] = 0;}
    }
  }
  cv::Mat clearance;
  cv::distanceTransform(free, clearance, cv::DIST_L2, 3);
  std::vector<double> best(w*h, std::numeric_limits<double>::infinity());
  std::vector<int> parent(w*h,-1);
  using Entry = std::pair<double,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> pending;
  auto heuristic = [&](int i) {return std::hypot(i%w-last%w, i/w-last/w);};
  best[first] = 0;
  pending.emplace(heuristic(first),first);
  while (!pending.empty()) {
    const auto [score,i] = pending.top(); pending.pop();
    if (score > best[i]+heuristic(i)) {continue;}
    if (i == last) {break;}
    for (int dy=-1; dy<=1; ++dy) {
      for (int dx=-1; dx<=1; ++dx) {
        const int x=i%w+dx, y=i/w+dy;
        if ((!dx && !dy) || x<0 || y<0 || x>=w || y>=h) {continue;}
        const double gap = clearance.at<float>(y,x)*stride*res;
        if (gap < .75) {continue;}
        const int j=y*w+x;
        const double next=best[i]+std::hypot(dx,dy)*(1.+.65/(gap*gap));
        if (next < best[j]) {
          best[j]=next; parent[j]=i; pending.emplace(next+heuristic(j),j);
        }
      }
    }
  }
  if (parent[last]<0) {return nav_msgs::msg::Path();}
  std::vector<cv::Point2f> corridor;
  for (int i=last; i>=0; i=parent[i]) {
    corridor.emplace_back(map.getOriginX()+(i%w+.5)*stride*res,
      map.getOriginY()+(i/w+.5)*stride*res);
  }
  std::reverse(corridor.begin(),corridor.end());
  corridor.front()={static_cast<float>(start.pose.position.x), static_cast<float>(start.pose.position.y)};
  corridor.back()={static_cast<float>(goal.pose.position.x), static_cast<float>(goal.pose.position.y)};
  using Space = ompl::base::ReedsSheppStateSpace;
  auto space=std::make_shared<Space>(turning_radius);
  ompl::base::ScopedState<Space> a(space),b(space);
  auto forward = std::make_shared<ompl::base::DubinsStateSpace>(turning_radius);
  auto sampleCurve = [&](const auto & state_space, auto curve, nav_msgs::msg::Path & path) {
      const double length = curve.length();
      double covered = 0.0;
      ompl::base::ScopedState<Space> sample(space);
      for (double segment : curve.length_) {
        const double distance = std::abs(segment);
        if (distance == 0.0) {continue;}
        const int count = std::max(1, static_cast<int>(std::ceil(distance * turning_radius / .10)));
        for (int j = 1; j <= count; ++j) {
          bool initialize = false;
          state_space.interpolate(a.get(), b.get(), (covered + distance * j / count) / length,
            initialize, curve, sample.get());
          path.poses.push_back(forwardPose(start, sample->getX(), sample->getY(), sample->getYaw()));
        }
        covered += distance;
      }
    };
  for (double epsilon : {1., .5, 1.5, .3, 2.}) {
    std::vector<cv::Point2f> points;
    cv::approxPolyDP(corridor,points,epsilon,false);
    if (points.size()<2) {continue;}
    a->setXY(start.pose.position.x,start.pose.position.y);
    a->setYaw(tf2::getYaw(start.pose.orientation));
    nav_msgs::msg::Path path;
    path.header=start.header;
    path.poses.push_back(start);
    for (size_t i=1;i<points.size();++i) {
      if (i+1==points.size()) {
        b->setXY(goal.pose.position.x,goal.pose.position.y);
        b->setYaw(tf2::getYaw(goal.pose.orientation));
      } else {
        const auto in=points[i]-points[i-1], out=points[i+1]-points[i];
        const auto tangent=in/cv::norm(in)+out/cv::norm(out);
        b->setXY(points[i].x,points[i].y); b->setYaw(std::atan2(tangent.y,tangent.x));
      }
      const auto curve = space->reedsShepp(a.get(), b.get());
      const auto dubins = forward->dubins(a.get(), b.get());
      // Avoid tiny reverse segments at intermediate waypoints when a
      // comparably short forward curve clears the same padded footprint.
      if (dubins.length() <= curve.length() + 0.3 / turning_radius) {
        nav_msgs::msg::Path segment;
        segment.poses.push_back(path.poses.back());
        sampleCurve(*forward, dubins, segment);
        if (sweptClear(segment, map, footprint)) {
          path.poses.insert(path.poses.end(), segment.poses.begin() + 1, segment.poses.end());
          a = b;
          continue;
        }
      }
      // Include gear changes and curvature transitions in the sampled curve.
      sampleCurve(*space, curve, path);
      a=b;
    }
    if (sweptClear(path,map,footprint)) {
      smoothShortReverse(path, map, footprint, turning_radius);
      return path;
    }
  }
  return nav_msgs::msg::Path();
}
}
