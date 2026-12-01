// Copyright 2026. Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <vector>
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ackermann_planner
{
// The preceding static layer supplies the exact map geometry and update bounds.
// Apply the frozen live master AFTER inflation, preserving every Nav2 cost byte.
class PreviewSnapshot : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    declareParameter("path", rclcpp::ParameterValue(std::string{}));
    declareParameter("width", rclcpp::ParameterValue(0));
    declareParameter("height", rclcpp::ParameterValue(0));
    auto node = node_.lock();
    const auto path = node->get_parameter(getFullName("path")).as_string();
    width_ = node->get_parameter(getFullName("width")).as_int();
    height_ = node->get_parameter(getFullName("height")).as_int();
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (width_ <= 0 || height_ <= 0 || in.tellg() != static_cast<int64_t>(width_) * height_) {
      throw std::runtime_error("Invalid pre-departure costmap snapshot size");
    }
    cells_.resize(static_cast<size_t>(width_) * height_);
    if (!in.seekg(0).read(reinterpret_cast<char *>(cells_.data()), cells_.size())) {
      throw std::runtime_error("Could not read pre-departure costmap snapshot");
    }
    enabled_ = true;
    current_ = false;
  }

  void reset() override {current_ = false;}
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(nav2_costmap_2d::Costmap2D & map, int x0, int y0, int x1, int y1) override
  {
    if (map.getSizeInCellsX() != static_cast<unsigned int>(width_) ||
      map.getSizeInCellsY() != static_cast<unsigned int>(height_)) {return;}
    for (int row = y0; row < y1; ++row) {
      const size_t offset = static_cast<size_t>(row) * width_ + x0;
      std::copy_n(cells_.data() + offset, x1 - x0, map.getCharMap() + offset);
    }
    current_ = true;
  }

private:
  int width_, height_;
  std::vector<unsigned char> cells_;
};
}  // namespace ackermann_planner
PLUGINLIB_EXPORT_CLASS(ackermann_planner::PreviewSnapshot, nav2_costmap_2d::Layer)
