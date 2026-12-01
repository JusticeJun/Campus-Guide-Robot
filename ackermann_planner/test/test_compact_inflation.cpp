#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <cstring>
#include <memory>
#include "gtest/gtest.h"
#include "pluginlib/class_loader.hpp"
#include "../src/compact_inflation.hpp"
#include "nav2_util/lifecycle_node.hpp"

template<class Layer>
class Inspectable : public Layer
{
public:
  size_t retained() const
  {
    size_t count = 0;
    for (const auto & bin : this->inflation_cells_) {count += bin.capacity();}
    return count;
  }
};

TEST(CompactInflation, SameFullAndPartialCostsWithoutRetainingInitialScratch)
{
  if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
  auto node = std::make_shared<nav2_util::LifecycleNode>("inflation_equivalence_test");
  nav2_costmap_2d::LayeredCostmap original("map", false, true), compact("map", false, true);
  const unsigned width = std::getenv("CAMPUS_INFLATION_BENCH") ? 4530 : 512;
  const unsigned height = std::getenv("CAMPUS_INFLATION_BENCH") ? 3672 : 512;
  original.resizeMap(width, height, .05, 0., 0.);
  compact.resizeMap(width, height, .05, 0., 0.);
  Inspectable<nav2_costmap_2d::InflationLayer> native;
  Inspectable<ackermann_planner::CompactInflation> bounded;
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  native.initialize(&original, "native", nullptr, node, group);
  bounded.initialize(&compact, "compact", nullptr, node, group);
  auto * a = original.getCostmap();
  auto * b = compact.getCostmap();
  const size_t count = width * height;
  // Large blocked exterior plus free corridor, with unknown and nonbinary costs.
  std::fill(a->getCharMap(), a->getCharMap()+count, 254);
  for (unsigned y=200; y<312; ++y) {
    for (unsigned x=0; x<width; ++x) {a->setCost(x,y,0);}
  }
  a->setCost(256,256,255);
  a->setCost(250,256,75);
  std::copy(a->getCharMap(), a->getCharMap()+count, b->getCharMap());
  native.updateCosts(*a, 0, 0, width, height);
  bounded.updateCosts(*b, 0, 0, width, height);
  EXPECT_EQ(0, std::memcmp(a->getCharMap(), b->getCharMap(), count));
  EXPECT_LT(bounded.retained(), native.retained());
  std::cout << "scratch bytes: native=" << native.retained()*sizeof(nav2_costmap_2d::CellData)
            << " compact=" << bounded.retained()*sizeof(nav2_costmap_2d::CellData) << std::endl;
  // New dynamic obstacle after the initial scratch has been released.
  a->setCost(270,256,254); b->setCost(270,256,254);
  native.updateCosts(*a, 240, 220, 300, 290);
  bounded.updateCosts(*b, 240, 220, 300, 290);
  EXPECT_EQ(0, std::memcmp(a->getCharMap(), b->getCharMap(), count));
}


TEST(CompactInflation, RuntimePluginNameLoadsAsNativeInflation) {
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");
  auto plugin = loader.createSharedInstance("ackermann_planner/CompactInflation");
  EXPECT_NE(nullptr, dynamic_cast<nav2_costmap_2d::InflationLayer *>(plugin.get()));
}
