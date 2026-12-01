#include "gtest/gtest.h"
#include "../src/controller.cpp"
TEST(AckermannCurvature, FailedDriveRequestUsesFeasibleArc) {
  EXPECT_DOUBLE_EQ(ackermann_rpp::feasibleCurvature(-0.804 / 0.25, 1.7), -1.0 / 1.7);
  EXPECT_DOUBLE_EQ(ackermann_rpp::feasibleCurvature(0.804 / 0.25, 1.7), 1.0 / 1.7);
  EXPECT_DOUBLE_EQ(ackermann_rpp::feasibleCurvature(0.12 / 0.35, 1.7), 0.12 / 0.35);
  EXPECT_THROW(ackermann_rpp::feasibleCurvature(NAN, 1.7), std::invalid_argument);
  EXPECT_THROW(ackermann_rpp::feasibleCurvature(1.0, 0.0), std::invalid_argument);
}

TEST(AckermannCurvature, UpcomingBendSlowsBeforeCarrotReachesCorner) {
  nav_msgs::msg::Path path;
  for(double x : {0., .5, 1., 1.5}) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=x; p.pose.orientation.w=1.; path.poses.push_back(p);
  }
  for(int i=1;i<=10;++i) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=1.5+2.*std::sin(i*.1);
    p.pose.position.y=2.*(1.-std::cos(i*.1));
    p.pose.orientation.w=1.;path.poses.push_back(p);
  }
  EXPECT_DOUBLE_EQ(ackermann_rpp::previewCurvature(path, 1.), 0.);
  EXPECT_NEAR(ackermann_rpp::previewCurvature(path, 2.), .5, 1e-8);
  std::reverse(path.poses.begin(), path.poses.end());
  EXPECT_NEAR(ackermann_rpp::previewCurvature(path, 2.), .5, 1e-8);
}

TEST(AckermannCurvature, PreviewDoesNotCrossCuspOrDuplicatePoints) {
  nav_msgs::msg::Path path;
  for(auto xy : {std::pair<double,double>{0,0},{0,0},{1,0},{.5,.5},{0,1}}) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=xy.first;p.pose.position.y=xy.second;
    p.pose.orientation.w=1.;path.poses.push_back(p);
  }
  EXPECT_DOUBLE_EQ(ackermann_rpp::previewCurvature(path, 2.), 0.);
}

TEST(Reversing, DirectionChangeStopsBeforeSwitchingAndWaitsForMeasuredStop) {
  ackermann_rpp::DirectionChange gate;
  EXPECT_FALSE(gate.wait(1, 0., 0.));
  EXPECT_TRUE(gate.wait(-1, .25, 1.));
  EXPECT_TRUE(gate.wait(-1, .1, 2.));
  EXPECT_TRUE(gate.wait(-1, 0., 3.));
  EXPECT_TRUE(gate.wait(-1, 0., 3.2));
  EXPECT_FALSE(gate.wait(-1, 0., 3.4));
  EXPECT_FALSE(gate.wait(-1, -.35, 4.));
  EXPECT_TRUE(gate.wait(1, -.2, 5.));
  EXPECT_TRUE(gate.wait(1, 0., 6.));
  EXPECT_FALSE(gate.wait(1, 0., 6.4));
}

TEST(Reversing, ExplicitReversePathDiffersFromForwardPathBehindRobot) {
  nav_msgs::msg::Path path;
  for(double x : {-2., -1., 0.}) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=x; p.pose.orientation.w=1.; path.poses.push_back(p);
  }
  EXPECT_EQ(ackermann_rpp::pathDirection(path), 1);
  std::reverse(path.poses.begin(),path.poses.end());
  EXPECT_EQ(ackermann_rpp::pathDirection(path), -1);
}

TEST(Reversing, FilledFootprintRejectsUnknownOccupiedAndMapEdges) {
  nav2_costmap_2d::Costmap2D map(100,100,.05,-2.5,-2.5,0);
  std::vector<geometry_msgs::msg::Point> footprint;
  for(auto xy : {std::pair<double,double>{.61,.335},{.61,-.335},{-.27,-.335},{-.27,.335}}) {
    geometry_msgs::msg::Point p; p.x=xy.first; p.y=xy.second; footprint.push_back(p);
  }
  EXPECT_TRUE(ackermann_rpp::knownFootprint(map,footprint,0.,0.,0.));
  map.setCost(50,50,255); // Inside, not just on the perimeter.
  EXPECT_FALSE(ackermann_rpp::knownFootprint(map,footprint,0.,0.,0.));
  map.setCost(50,50,254);
  EXPECT_FALSE(ackermann_rpp::knownFootprint(map,footprint,0.,0.,0.));
  map.setCost(50,50,150); // Soft inflation isn't an additional hard margin.
  EXPECT_TRUE(ackermann_rpp::knownFootprint(map,footprint,0.,0.,0.));
  EXPECT_FALSE(ackermann_rpp::knownFootprint(map,footprint,-2.4,0.,0.));
}


TEST(Reversing, StationaryVelocityNoiseDoesNotInterruptSameGearDeparture) {
  ackermann_rpp::DirectionChange gate;
  EXPECT_FALSE(gate.wait(1, -.08, 0.));
  EXPECT_FALSE(gate.wait(1, .04, .05));
  EXPECT_FALSE(gate.wait(1, -.06, .10));
  EXPECT_FALSE(gate.wait(1, .3, .15));
  EXPECT_TRUE(gate.wait(1, -.2, .20));  // Real opposite motion is still stopped.
  EXPECT_TRUE(gate.wait(-1, .08, .25)); // Gear change requires measured stop.
}
