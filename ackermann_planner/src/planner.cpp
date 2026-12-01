// Native search setup/conversion follows Nav2 Humble SmacPlannerHybrid.
// Copyright (c) 2020, Samsung Research America; Applied Electric Vehicles Pty Ltd.
// Copyright 2026. Licensed under the Apache License, Version 2.0.
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "nav2_smac_planner/utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "guided_path.hpp"
#include "leg_cache.hpp"
#ifdef ACKERMANN_SMAC_1_1_20
#include <array>
#include <dlfcn.h>
#include <fstream>
#include <openssl/sha.h>
#include "fresh_obstacle_heuristic.hpp"
#include "rcpputils/scope_exit.hpp"
#endif

namespace ackermann_planner
{
using nav2_smac_planner::NodeHybrid;
using nav2_smac_planner::SearchInfo;
using nav2_smac_planner::AStarAlgorithm;
using Clock = std::chrono::steady_clock;

#ifdef ACKERMANN_SMAC_1_1_20
// Check once at configuration. A different runtime library uses its native reset.
static bool matchesCompiledSmac()
{
  Dl_info library{};
  if (!dladdr(reinterpret_cast<const void *>(&NodeHybrid::resetObstacleHeuristic), &library) ||
    !library.dli_fname)
  {
    return false;
  }
  std::ifstream input(library.dli_fname, std::ios::binary | std::ios::ate);
  if (input.tellg() != ACKERMANN_SMAC_SIZE) {return false;}
  std::vector<unsigned char> bytes(ACKERMANN_SMAC_SIZE);
  if (!input.seekg(0).read(reinterpret_cast<char *>(bytes.data()), bytes.size())) {return false;}
  constexpr std::array<unsigned char, SHA256_DIGEST_LENGTH> expected{ACKERMANN_SMAC_DIGEST};
  std::array<unsigned char, SHA256_DIGEST_LENGTH> actual{};
  return SHA256(bytes.data(), bytes.size(), actual.data()) && actual == expected;
}
#endif

class Search : public AStarAlgorithm<NodeHybrid>
{
public:
  Search(nav2_smac_planner::MotionModel model, const SearchInfo & info)
  : AStarAlgorithm<NodeHybrid>(model, info) {}

  void reuseTables(bool unknown, int iterations, int approach, double seconds,
    float lookup, unsigned int bins)
  {
    // configure() has just created these identical native static tables. Avoid
    // paying the Reeds-Shepp table construction cost again for each retry.
    _is_initialized = true;
    initialize(unknown, iterations, approach, seconds, lookup, bins);
  }

  void prepare(const SearchInfo & info, double seconds,
    nav2_smac_planner::GridCollisionChecker * checker)
  {
    _search_info = info;
    _max_planning_time = seconds;
    _expander = std::make_unique<nav2_smac_planner::AnalyticExpansion<NodeHybrid>>(
      _motion_model, info, _traverse_unknown, _dim3_size);
    setCollisionChecker(checker);  // Clears per-attempt graph, never reuses visited nodes.
    // Humble stores traversal weights in a static motion table. Reset them on
    // EVERY attempt, even when dimensions match, so fallback cannot leak into
    // the next primary request. The costmap and planner mutexes are held.
    NodeHybrid::initMotionModel(_motion_model, _x_size, _y_size, _dim3_size, _search_info);
  }

  void setRequestGoal(unsigned int x, unsigned int y, unsigned int heading)
  {
#ifdef ACKERMANN_SMAC_1_1_20
    if (compatible_reset_ && has_goal_ && !_search_info.cache_obstacle_heuristic && _start &&
      refreshObstacleHeuristic(*_costmap, _start->pose.x, _start->pose.y, x, y))
    {
      // Native setGoal still registers the goal in the fresh search graph.
      // Only suppress its duplicate reset: we just rebuilt the whole grid,
      // cleared all expanded costs and seeded the queue for this start.
      const auto restore = rcpputils::make_scope_exit(
        [this]() {_search_info.cache_obstacle_heuristic = false;});
      // Humble checks both the cache flag and goal coordinates before its
      // reset. The fresh grid above was already seeded for this exact goal.
      _goal_coordinates = NodeHybrid::Coordinates(x, y, heading);
      _search_info.cache_obstacle_heuristic = true;
      setGoal(x, y, heading);
      return;
    }
#endif
    setGoal(x, y, heading);
    has_goal_ = true;
  }

private:
#ifdef ACKERMANN_SMAC_1_1_20
  const bool compatible_reset_{matchesCompiledSmac()};
#endif
  bool has_goal_{false};
};

class GuardedHybrid : public nav2_smac_planner::SmacPlannerHybrid
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    SmacPlannerHybrid::configure(parent, name, tf, map);
    auto node = parent.lock();
    std::vector<std::string> plugins;
    node->get_parameter("planner_plugins", plugins);
    if (plugins.size() != 1 || _downsample_costmap || _allow_unknown ||
      _costmap_ros->getUseRadius() || _smoother) {
      throw std::runtime_error("GuardedHybrid requires one polygon-footprint planner, native resolution, known space and no smoothing");
    }
    nav2_util::declare_parameter_if_not_declared(node, name+".fallback_total_time",
      rclcpp::ParameterValue(12.0));
    node->get_parameter(name+".fallback_total_time", total_seconds_);
    if (!std::isfinite(total_seconds_) || total_seconds_ < _max_planning_time) {
      throw std::runtime_error("fallback_total_time must cover the primary planning budget");
    }
    nav2_util::declare_parameter_if_not_declared(node, name+".unlimited_preview",
      rclcpp::ParameterValue(false));
    node->get_parameter(name+".unlimited_preview", unlimited_preview_);
    search_ = std::make_unique<Search>(_motion_model, _search_info);
    search_->reuseTables(_allow_unknown, _max_iterations, _max_on_approach_iterations,
      _max_planning_time, _lookup_table_dim, _angle_quantizations);
  }

  void activate() override
  {
    SmacPlannerHybrid::activate();
    _dyn_params_handler.reset();
    // Static table reuse is valid for this configured geometry only. Require
    // lifecycle reconfiguration for planner parameter changes, not a silent
    // partial update of either the native search or fallback.
    auto node = _node.lock();
    _dyn_params_handler = node->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result; result.successful = true;
        for (const auto & param : params) {
          if (param.get_name().rfind(_name+".", 0) == 0) {
            result.successful = false;
            result.reason = "Reconfigure GuardedHybrid lifecycle to change planner parameters";
          }
        }
        return result;
      });
  }

  void cleanup() override {leg_cache_ = LegCache{}; search_.reset(); SmacPlannerHybrid::cleanup();}

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    std::lock_guard<std::mutex> reinit(_mutex);
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*_costmap->getMutex());
    const auto began = Clock::now();
    const auto request_stamp = _clock->now();
    auto elapsed = [&]() {return std::chrono::duration<double>(Clock::now()-began).count();};
    const auto footprint = _costmap_ros->getRobotFootprint();
    const double turning_radius = _search_info.minimum_turning_radius * _costmap->getResolution();
    const bool reeds_shepp = _motion_model == nav2_smac_planner::MotionModel::REEDS_SHEPP;
    const double distance = std::hypot(goal.pose.position.x - start.pose.position.x,
      goal.pose.position.y - start.pose.position.y);
    // Reject invalid poses before running a coarse search or indexing its grid.
    for (const auto & pose : {start.pose, goal.pose}) {
      unsigned int x, y;
      if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
        !std::isfinite(tf2::getYaw(pose.orientation)) ||
        !_costmap->worldToMap(pose.position.x, pose.position.y, x, y))
      {
        throw std::runtime_error("Invalid pose or pose outside costmap");
      }
    }
    if (!unlimited_preview_) {
      auto retained = leg_cache_.lookup(start, goal, *_costmap, footprint);
      if (!retained.poses.empty()) {
        retained.header.stamp = request_stamp;
        for (auto & pose : retained.poses) {pose.header = retained.header;}
        RCLCPP_INFO(_logger, "search_stage=revalidated_leg swept_clear=1 total_seconds=%.4f", elapsed());
        return publish(std::move(retained));
      }
    }
    _collision_checker.setFootprint(footprint, false,
      nav2_smac_planner::findCircumscribedCost(_costmap_ros));
    auto attempt = [&](const char * label, const SearchInfo & info, bool reverse,
        double attempt_limit) {
        const double search_budget = unlimited_preview_ ? std::numeric_limits<double>::infinity() :
          std::max(0.0, total_seconds_ - elapsed());
        const double budget = std::min(search_budget, attempt_limit);
        nav_msgs::msg::Path path;
        if (budget <= 0.0) {return path;}
        const auto a = reverse ? opposite(goal) : start;
        const auto b = reverse ? opposite(start) : goal;
        path = search(a, b, info, budget);
        if (reverse && !path.poses.empty()) {
          std::reverse(path.poses.begin(), path.poses.end());
          for (auto & p : path.poses) {p = opposite(p);}
          // The inverse goal's tolerance must not relocate the actual start.
          const auto & p = path.poses.front().pose;
          const double dyaw = tf2::getYaw(p.orientation)-tf2::getYaw(start.pose.orientation);
          if (std::hypot(p.position.x-start.pose.position.x, p.position.y-start.pose.position.y) >
            _costmap->getResolution()*std::sqrt(2.0) ||
            std::abs(std::atan2(std::sin(dyaw),std::cos(dyaw))) > _angle_bin_size/2+0.001) {
            path.poses.clear();
          }
        }
        const bool generated = !path.poses.empty();
        size_t contact = 0;
        bool clear = generated && sweptClear(path, *_costmap, footprint, &contact);
        if (!clear && contact && detourAroundContact(path, contact, *_costmap, footprint, turning_radius)) {
          clear = true;
          RCLCPP_INFO(_logger, "Validated local detour at candidate pose %zu", contact);
        }
        RCLCPP_INFO(_logger, "search_stage=%s generated=%d swept_clear=%d total_seconds=%.4f",
          label, generated, clear, elapsed());
        if (!clear) {path.poses.clear();}
        last_generated_ = generated;
        return path;
      };
    bool corridor_attempted = false;
    auto try_corridor = [&]() {
        nav_msgs::msg::Path corridor;
        if (!corridor_attempted && reeds_shepp && distance > 8.)
        {
          corridor_attempted = true;
          corridor = guidedPath(start, goal, *_costmap, footprint, turning_radius);
          if (!corridor.poses.empty()) {
            preferForwardStart(corridor, start, *_costmap, footprint, turning_radius);
            // The start pose can carry an older localization TF stamp. Keep
            // the plan's own epoch so the guard can distinguish it from paths
            // computed before the current goal or a localization recovery.
            corridor.header.stamp = request_stamp;
            for (auto & pose : corridor.poses) {pose.header = corridor.header;}
          }
          RCLCPP_INFO(_logger, "search_stage=corridor swept_clear=%d total_seconds=%.4f",
            !corridor.poses.empty(), elapsed());
        }
        return corridor;
      };
    // On long legs, keep a collision-checked route as soon as one exists.
    // Compare a reverse departure with a brief native search when available.
    if (!corridor_attempted && distance >= 70.0) {
      auto corridor = try_corridor();
      if (corridor.poses.size() > 1) {
        if (!startsForward(corridor.poses[0], corridor.poses[1])) {
          auto primary = attempt("primary_comparison", _search_info, false, 0.75);
          if (!primary.poses.empty() && travelCost(primary, primary.poses.size()) <
            travelCost(corridor, corridor.poses.size()))
          {
            return publish(std::move(primary));
          }
        }
        return publish(std::move(corridor));
      }
    }

    // A fresh search discards its open set. With the usual 0.15 traversal
    // weight the old focused retry restarted the identical search after 5 s.
    // On long legs spend those two slices on one search, within the same
    // live deadline. Keep the remaining time for a distinct fallback.
    const double standard = unlimited_preview_ ?
      std::numeric_limits<double>::infinity() : _max_planning_time;
    const double primary_budget = distance > _search_info.analytic_expansion_max_length *
      _costmap->getResolution() && _search_info.retrospective_penalty == 0.15f ?
      2.0 * standard : standard;
    auto plan = attempt("primary", _search_info, false, primary_budget);
    if (!plan.poses.empty()) {
      if (!unlimited_preview_) {leg_cache_.remember(start, goal, plan);}
      return publish(std::move(plan));
    }
    const bool primary_generated = last_generated_;
    if (primary_generated) {
      // A path found by the grid search can graze a live obstacle when
      // interpolated with the padded body. Try a wider berth on this same
      // costmap before changing the analytic connection or search direction.
      auto clearance = _search_info;
      clearance.cost_penalty *= 2.0f;
      // Focus the more expensive clearance search within the per-attempt budget.
      clearance.retrospective_penalty = std::max(0.35f, clearance.retrospective_penalty);
      plan = attempt("clearance", clearance, false, standard);
      if (!plan.poses.empty()) {return publish(std::move(plan));}
    }
    // Keep the order and geometry of the original successful Smac searches.
    SearchInfo fallback = _search_info;
    if (primary_generated) {
      fallback.analytic_expansion_max_length = 30.0 / _costmap->getResolution();
    } else {
      fallback.retrospective_penalty = _search_info.retrospective_penalty == 0.15f ?
        0.30f : 0.15f;
    }
    plan = attempt(primary_generated ? "analytic" : "focused", fallback, false, standard);
    if (!plan.poses.empty()) {return publish(std::move(plan));}
    if (last_generated_) {
      fallback = _search_info;
      fallback.retrospective_penalty = 0.30;
      plan = attempt("focused_boundary", fallback, false, standard);
    } else {
      // Reverse the search direction, not the requested driving direction. The
      // restored route is checked with the actual asymmetric body footprint.
      plan = attempt("inverse", _search_info, true, standard);
    }
    if (plan.poses.empty()) {plan = try_corridor();}
    return publish(std::move(plan));
  }

private:
  static geometry_msgs::msg::PoseStamped opposite(geometry_msgs::msg::PoseStamped p)
  {
    const double yaw = tf2::getYaw(p.pose.orientation)+M_PI;
    p.pose.orientation.x = p.pose.orientation.y = 0.0;
    p.pose.orientation.z = std::sin(yaw/2); p.pose.orientation.w = std::cos(yaw/2);
    return p;
  }

  nav_msgs::msg::Path search(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal, const SearchInfo & info, double seconds)
  {
    search_->prepare(info, seconds, &_collision_checker);
    auto coords = [&](const geometry_msgs::msg::PoseStamped & p) {
        unsigned int x, y;
        const double yaw = tf2::getYaw(p.pose.orientation);
        if (!std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y) ||
          !std::isfinite(yaw) || !_costmap->worldToMap(p.pose.position.x, p.pose.position.y, x, y)) {
          throw std::runtime_error("Invalid pose or pose outside costmap");
        }
        double angle = std::round(yaw/_angle_bin_size);
        while (angle < 0) {angle += _angle_quantizations;}
        if (angle >= _angle_quantizations) {angle -= _angle_quantizations;}
        return std::array<unsigned int,3>{x,y,static_cast<unsigned int>(angle)};
      };
    const auto a = coords(start), b = coords(goal);
    search_->setStart(a[0],a[1],a[2]); search_->setRequestGoal(b[0],b[1],b[2]);
    nav_msgs::msg::Path plan;
    plan.header.stamp = _clock->now(); plan.header.frame_id = _global_frame;
    geometry_msgs::msg::PoseStamped p; p.header = plan.header;
    if (a == b) {
      p.pose = start.pose; p.pose.orientation = goal.pose.orientation;
      plan.poses.push_back(p); return plan;
    }
    NodeHybrid::CoordinateVector path;
    int iterations = 0;
    try {
      if (!search_->createPath(path, iterations, _tolerance/static_cast<float>(_costmap->getResolution()))) {
        return plan;
      }
    } catch (const std::runtime_error & e) {
      RCLCPP_WARN(_logger, "Search rejected: %s", e.what()); return plan;
    }
    plan.poses.reserve(path.size());
    for (int i = static_cast<int>(path.size())-1; i >= 0; --i) {
      p.pose = nav2_smac_planner::getWorldCoords(path[i].x,path[i].y,_costmap);
      p.pose.orientation = nav2_smac_planner::getWorldOrientation(path[i].theta);
      plan.poses.push_back(p);
    }
    return plan;
  }

  nav_msgs::msg::Path publish(nav_msgs::msg::Path plan)
  {
    if (!plan.poses.empty() && _raw_plan_publisher->get_subscription_count() > 0) {
      _raw_plan_publisher->publish(plan);
    }
    return plan;
  }
  LegCache leg_cache_;
  std::unique_ptr<Search> search_;
  double total_seconds_ = 12.0;
  bool unlimited_preview_ = false;
  bool last_generated_ = false;
};
}  // namespace ackermann_planner
PLUGINLIB_EXPORT_CLASS(ackermann_planner::GuardedHybrid, nav2_core::GlobalPlanner)
