// Copyright 2026 Campus Guide Robot contributors
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <thread>
#include "gtest/gtest.h"
#include "../src/localization_ready.cpp"

class Work : public BT::StatefulActionNode
{
public:
  Work(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {++starts; return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
  void onHalted() override {++halts;}
  int starts{0};
  int halts{0};
};

TEST(LocalizationReady, HaltsSubtreeKeepsOuterGoalAndRestartsWork)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_localization_pause");
  auto publisher = node->create_publisher<std_msgs::msg::Bool>("/navigation/ready", 1);
  auto board = BT::Blackboard::create();
  board->set("node", node);
  board->set("goal", std::string("original_destination"));
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<LocalizationReady>("LocalizationReady");
  factory.registerNodeType<Work>("Work");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>"
    "<LocalizationReady path='{path}'><Work/></LocalizationReady></BehaviorTree></root>", board);
  auto work = dynamic_cast<Work *>(tree.nodes.at(1).get());
  ASSERT_NE(work, nullptr);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(work->starts, 0);
  auto publish = [&](bool ready) {
      std_msgs::msg::Bool msg;
      msg.data = ready;
      // Allow local DDS discovery/delivery while repeatedly exercising the real tree.
      for (int i = 0; i < 50; ++i) {
        publisher->publish(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
      }
    };
  publish(true);
  EXPECT_EQ(work->starts, 1);
  nav_msgs::msg::Path cached;
  cached.poses.resize(2);
  board->set("path", cached);
  publish(false);
  EXPECT_EQ(work->halts, 1);
  EXPECT_EQ(work->starts, 1);
  EXPECT_TRUE(board->get<nav_msgs::msg::Path>("path").poses.empty());
  publish(true);
  EXPECT_EQ(work->starts, 2);
  EXPECT_EQ(board->get<std::string>("goal"), "original_destination");
  tree.haltTree();  // Outer cancellation still halts child work normally.
  EXPECT_EQ(work->halts, 2);
  rclcpp::shutdown();
}

#include <fstream>
#include <sstream>

// Use Nav2's real pipeline with the production replanning subtree. Sensor and
// action results are controlled independently: a distant global obstruction is
// not equivalent to the local controller reporting an unsafe swept arc.
class PendingPlan : public BT::StatefulActionNode {
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::string>("planner_id"), BT::OutputPort<nav_msgs::msg::Path>("path")};
  }
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override {
    auto state=config().blackboard->get<std::string>("plan_result");
    if(state=="pending") {return BT::NodeStatus::RUNNING;}
    if(state=="failed") {return BT::NodeStatus::FAILURE;}
    nav_msgs::msg::Path path;path.header.frame_id="map";
    path.poses.push_back(getInput<geometry_msgs::msg::PoseStamped>("goal").value());
    setOutput("path",path);return BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {}
};

class TrackingAction : public BT::StatefulActionNode {
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<std::string>("controller_id"), BT::InputPort<std::string>("goal_checker_id")};
  }
  BT::NodeStatus onStart() override {++starts;return onRunning();}
  BT::NodeStatus onRunning() override {
    ++ticks;
    return config().blackboard->get<bool>("local_collision") ?
      BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;
  }
  void onHalted() override {++halts;}
  int starts{0},ticks{0},halts{0};
};

class EveryTick : public BT::DecoratorNode {
public:
  using BT::DecoratorNode::DecoratorNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("hz")};}
  BT::NodeStatus tick() override {return child_node_->executeTick();}
};

TEST(ReplanningPipeline, DistantObstructionDoesNotHaltButLocalCollisionStillDoes)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libnav2_pipeline_sequence_bt_node.so");
  factory.registerNodeType<EveryTick>("RateController");
  factory.registerNodeType<PendingPlan>("ComputePathToPose");
  factory.registerNodeType<TrackingAction>("FollowPath");
  factory.registerNodeType<PathGoalMatches>("PathGoalMatches");
  factory.registerNodeType<SelectEfficientPath>("SelectEfficientPath");
  factory.registerSimpleCondition("PathTracksRobot", [](BT::TreeNode &) {
    return BT::NodeStatus::SUCCESS;
  }, {BT::InputPort<nav_msgs::msg::Path>("path")});
  factory.registerSimpleCondition("PathExpiringTimer", [](BT::TreeNode &) {
    return BT::NodeStatus::FAILURE;
  }, {BT::InputPort<nav_msgs::msg::Path>("path"), BT::InputPort<double>("seconds")});
  factory.registerSimpleCondition("IsPathValid", [](BT::TreeNode & node) {
    return node.config().blackboard->get<bool>("global_path_valid") ?
      BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }, {BT::InputPort<nav_msgs::msg::Path>("path"), BT::InputPort<int>("server_timeout")});
  // Register the legacy node too, so restoring it makes this test fail on
  // behavior rather than merely on an unregistered XML tag.
  factory.registerNodeType<YieldToObstacle>("YieldToObstacle");
  auto board=BT::Blackboard::create();
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";
  goal.pose.position.x=8.;goal.pose.orientation.w=1.;board->set("goal",goal);
  board->set("plan_result",std::string("success"));
  board->set("global_path_valid",true);board->set("local_collision",false);
  std::ifstream stream(LIDAR_TREE_PATH);std::stringstream buffer;buffer<<stream.rdbuf();
  auto xml=buffer.str();auto begin=xml.find("<PipelineSequence");
  auto end=xml.find("</PipelineSequence>",begin)+19;
  auto tree=factory.createTreeFromText(
    "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"+
    xml.substr(begin,end-begin)+"</BehaviorTree></root>",board);
  TrackingAction * controller=nullptr;
  for(auto & node:tree.nodes) {
    if(auto action=dynamic_cast<TrackingAction *>(node.get())) {controller=action;}
  }
  ASSERT_NE(controller,nullptr);
  ASSERT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
  ASSERT_EQ(controller->starts,1);
  board->set("global_path_valid",false);board->set("plan_result",std::string("pending"));
  for(int i=0;i<30;++i) {ASSERT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);}
  EXPECT_EQ(controller->starts,1);EXPECT_EQ(controller->halts,0);
  EXPECT_EQ(controller->ticks,31);
  board->set("local_collision",true);
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
  // Restart under safe local conditions, then fail a pending replan. An
  // invalid old route must not be accepted as a fallback after that failure.
  board->set("local_collision",false);board->set("plan_result",std::string("success"));
  ASSERT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
  board->set("plan_result",std::string("pending"));
  ASSERT_EQ(tree.tickRoot(),BT::NodeStatus::RUNNING);
  board->set("plan_result",std::string("failed"));
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
  EXPECT_EQ(controller->halts,1);
}

class ReplanTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    board = BT::Blackboard::create();
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 8.0;
    goal.pose.orientation.w = 1.0;
    board->set("goal", goal);
    factory.registerNodeType<PathGoalMatches>("PathGoalMatches");
    factory.registerSimpleCondition("PathTracksRobot", [this](BT::TreeNode &) {
      return path_connected ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, {BT::InputPort<std::string>("path")});
    factory.registerSimpleAction("SelectEfficientPath", [](BT::TreeNode & node) {
      std::string path; node.getInput("candidate", path); node.setOutput("selected", path);
      return BT::NodeStatus::SUCCESS;
    }, {BT::InputPort<std::string>("candidate"), BT::InputPort<std::string>("current"),
        BT::OutputPort<std::string>("selected")});
    factory.registerSimpleAction("ComputePathToPose", [this](BT::TreeNode & node) {
      node.setOutput("path", plan_ok ? std::string("route_A") : std::string(""));
      if (change_goal_during_plan) {
        auto changed = board->get<geometry_msgs::msg::PoseStamped>("goal");
        changed.pose.position.y += 1.0;
        board->set("goal", changed);
      }
      return plan_ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::string>("planner_id"), BT::OutputPort<std::string>("path")});
    factory.registerSimpleCondition("IsPathValid", [this](BT::TreeNode & node) {
      ++validation_calls;
      std::string path;
      return node.getInput("path", path) && !path.empty() && path_valid ?
             BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, {BT::InputPort<std::string>("path"), BT::InputPort<int>("server_timeout")});
    // Exercise the production subtree, including typed SetBlackboard copies.
    std::ifstream stream(LIDAR_TREE_PATH);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    auto xml = buffer.str();
    const auto begin = xml.find("<Fallback name=\"ReplanOrKeepValid\">");
    ASSERT_NE(begin, std::string::npos);
    // Extract this fallback only, even when enclosed by a reuse gate.
    size_t end=begin, depth=0;
    do {
      auto open=xml.find("<Fallback", end), close=xml.find("</Fallback>", end);
      if(open!=std::string::npos && open<close) {++depth;end=open+9;}
      else {--depth;end=close+11;}
    } while(depth>0);
    tree = factory.createTreeFromText(
      "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>" +
      xml.substr(begin, end - begin) + "</BehaviorTree></root>", board);
  }
  bool plan_ok{true}, path_valid{true}, path_connected{true}, change_goal_during_plan{false};
  int validation_calls{0};
  BT::Blackboard::Ptr board;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
};

TEST_F(ReplanTest, FailedReplanKeepsOnlyCollisionValidatedPath)
{
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  plan_ok = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(board->get<std::string>("path"), "route_A");
  EXPECT_EQ(board->get<std::string>("candidate_path"), "");
  EXPECT_EQ(validation_calls, 1);
  path_valid = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(ReplanTest, NoFallbackBeforeFirstPlan)
{
  plan_ok = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(validation_calls, 0);
}

TEST_F(ReplanTest, NewGoalYawCannotReuseOldPath)
{
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  auto goal = board->get<geometry_msgs::msg::PoseStamped>("goal");
  goal.pose.orientation.z = 1.0;
  goal.pose.orientation.w = 0.0;
  board->set("goal", goal);
  plan_ok = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(validation_calls, 0);
}

TEST_F(ReplanTest, FailedReplanCannotReuseDisconnectedPath)
{
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  plan_ok = false;
  path_connected = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST(PathTracking, EarlyReplanKeepsSmallOffsetsAndDoesNotSkipReverseSegment)
{
  nav_msgs::msg::Path path; path.header.frame_id="map";
  for(auto xy : {std::pair<double,double>{0.,0.},{1.,0.},{0.,.5},{2.,.5}}) {
    geometry_msgs::msg::PoseStamped p;p.pose.orientation.w=1.;
    p.pose.position.x=xy.first;p.pose.position.y=xy.second;path.poses.push_back(p);
  }
  geometry_msgs::msg::PoseStamped robot;robot.header.frame_id="map";
  robot.pose.position.y=.3;
  EXPECT_TRUE(pathTracksPose(path,robot));
  robot.pose.position.y=.5;
  EXPECT_FALSE(pathTracksPose(path,robot));
  robot.header.frame_id="odom";
  EXPECT_FALSE(pathTracksPose(path,robot));
}

TEST(PathTracking, WaypointOrderAndHeadingMustMatch)
{
  BT::BehaviorTreeFactory factory;factory.registerNodeType<PathGoalsMatch>("PathGoalsMatch");
  auto board=BT::Blackboard::create();
  std::vector<geometry_msgs::msg::PoseStamped> goals(2);
  goals[0].header.frame_id=goals[1].header.frame_id="map";
  goals[1].pose.position.x=2.;board->set("goals",goals);board->set("cached",goals);
  auto tree=factory.createTreeFromText(
    "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>"
    "<PathGoalsMatch goals='{goals}' path_goals='{cached}'/>"
    "</BehaviorTree></root>",board);
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
  std::reverse(goals.begin(),goals.end());board->set("goals",goals);
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::FAILURE);
}

TEST_F(ReplanTest, GoalChangedDuringPlanningCannotCommitOldResult)
{
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  change_goal_during_plan = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(validation_calls, 0);
}

TEST(PathSelection, KeepsSimilarPathAndAdoptsSubstantialRemainingImprovement)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<SelectEfficientPath>("SelectEfficientPath");
  auto board = BT::Blackboard::create();
  auto path = [](std::initializer_list<std::pair<double,double>> xy) {
    nav_msgs::msg::Path p; p.header.frame_id = "map";
    for (auto point : xy) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = point.first; pose.pose.position.y = point.second;
      pose.pose.orientation.w = 1.0; p.poses.push_back(pose);
    }
    return p;
  };
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"
    "<SelectEfficientPath candidate='{candidate}' current='{current}' selected='{selected}'/>"
    "</BehaviorTree></root>", board);
  auto old = path({{0,0},{5,1},{10,0}});
  board->set("current", old);
  board->set("candidate", path({{0,0},{5,-1},{10,0}}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("selected"), old);
  board->set("current", path({{0,0},{5,4},{10,0}}));
  auto direct = path({{0,0},{5,0},{10,0}});
  board->set("candidate", direct);
  tree.tickRoot();
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("selected"), direct);
  // A geometrically short manoeuvre is not better if it introduces reversing
  // and gear changes. Forward-only route selection remains unchanged.
  old = path({{0,0},{5,4},{10,0}});
  board->set("current", old);
  board->set("candidate", path({{0,0},{-1,0},{0,0},{10,0}}));
  tree.tickRoot();
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("selected"), old);
  // A meaningful shortcut with one reverse leg should beat a large forward
  // detour (cost 8 vs ~9.3), while still paying for the gear transition.
  board->set("current", path({{0,0},{2,4.2},{4,0}}));
  auto manoeuvre = path({{0,0},{-1,0},{4,0}});
  board->set("candidate", manoeuvre);
  tree.tickRoot();
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("selected"), manoeuvre);
  board->set("candidate", direct);
  old = path({{-10,0},{0,0},{5,0},{10,0}});
  board->set("current", old);
  tree.tickRoot();
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("selected"), direct);
}

TEST(PathSelection, ResumedRouteDropsTraveledPrefixWithoutChangingRemainingGeometry)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<SelectEfficientPath>("SelectEfficientPath");
  auto board = BT::Blackboard::create();
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"
    "<SelectEfficientPath candidate='{candidate}' current='{current}' selected='{current}'/>"
    "</BehaviorTree></root>", board);
  nav_msgs::msg::Path old;
  old.header.frame_id = "map";
  for (int i = 0; i <= 400; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = i * .1;
    pose.pose.orientation.w = 1.;
    old.poses.push_back(pose);
  }
  nav_msgs::msg::Path remaining = old;
  remaining.poses.erase(remaining.poses.begin(), remaining.poses.begin() + 330);
  auto candidate = remaining;
  // Similar candidate should not change the retained route's shape.
  for (auto & pose : candidate.poses) {pose.pose.position.y = .05;}
  board->set("current", old);
  board->set("candidate", candidate);
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("current"), remaining);
  tree.haltTree(); // Recovery must not restore the path near x=0.
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("current"), remaining);
  candidate.poses.erase(candidate.poses.begin(), candidate.poses.end() - 1);
  board->set("candidate", candidate);
  ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  auto selected = board->get<nav_msgs::msg::Path>("current");
  ASSERT_EQ(selected.poses.size(), 1u);
  EXPECT_EQ(selected.poses.back(), old.poses.back());
}

TEST(ObstacleYield, PausesOnceBeforeDetourButNewGoalDoesNotInheritPause)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<YieldToObstacle>("YieldToObstacle");
  bool valid = true;
  factory.registerSimpleCondition("Valid", [&](BT::TreeNode &) {
    return valid ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });
  auto board = BT::Blackboard::create();
  geometry_msgs::msg::PoseStamped goal; goal.header.frame_id = "map";
  goal.pose.orientation.w = 1.; board->set("goal", goal);
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Test'><BehaviorTree ID='Test'>"
    "<YieldToObstacle goal='{goal}' path_goal='{cached}'><Valid/></YieldToObstacle>"
    "</BehaviorTree></root>", board);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS); // First goal has no old path.
  board->set("cached", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  valid = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE); // Cancels FollowPath, enters Wait.
  tree.haltTree();
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS); // After recovery, permit detour.
  valid = true; tree.tickRoot(); valid = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE); // A new obstruction waits again.
  goal.pose.position.x = 1.; board->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS); // New goal can plan immediately.
}

TEST(OperatorPause, PreservesOuterGoalWhileControllerIsHalted)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_operator_pause");
  auto publisher = node->create_publisher<std_msgs::msg::Bool>(
    "/navigation/operator_paused", rclcpp::QoS(1).transient_local());
  auto board = BT::Blackboard::create(); board->set("node", node);
  board->set("goal", std::string("same_destination"));
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<OperatorPause>("OperatorPause");
  factory.registerNodeType<Work>("Work");
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>"
    "<OperatorPause><Work/></OperatorPause></BehaviorTree></root>", board);
  auto work = dynamic_cast<Work *>(tree.nodes.at(1).get());
  ASSERT_NE(work, nullptr);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(work->starts, 1);
  auto publish = [&](bool paused) {
    std_msgs::msg::Bool msg; msg.data=paused;
    for(int i=0;i<50;++i) {
      publisher->publish(msg); std::this_thread::sleep_for(std::chrono::milliseconds(10));
      EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
    }
  };
  publish(true); EXPECT_EQ(work->halts,1); EXPECT_EQ(work->starts,1);
  publish(true); EXPECT_EQ(work->halts,1); // No progress timer executes while paused.
  publish(false); EXPECT_EQ(work->starts,2);
  EXPECT_EQ(board->get<std::string>("goal"),"same_destination");
  tree.haltTree(); EXPECT_EQ(work->halts,2);
  rclcpp::shutdown();
}

TEST(Recovery, InvalidatesFailedPathButPreservesOuterGoal)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<InvalidateCurrentPath>("InvalidateCurrentPath");
  auto board=BT::Blackboard::create();
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.position.x=8.;
  board->set("goal",goal);board->set("path_goal",goal);
  nav_msgs::msg::Path path;path.poses.push_back(goal);board->set("path",path);
  auto tree=factory.createTreeFromText(
    "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>"
    "<InvalidateCurrentPath path='{path}' path_goal='{path_goal}'/>"
    "</BehaviorTree></root>",board);
  EXPECT_EQ(tree.tickRoot(),BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(board->get<nav_msgs::msg::Path>("path").poses.empty());
  EXPECT_TRUE(board->get<geometry_msgs::msg::PoseStamped>("path_goal").header.frame_id.empty());
  EXPECT_EQ(board->get<geometry_msgs::msg::PoseStamped>("goal"),goal);
}

TEST(Recovery, FieldRunAndPersistentBlockage)
{
  // Measured odometry at each controller rejection in the cafe run.
  const double points[][2] = {{2.12,1.59},{2.18,1.87},{2.21,3.34},{3.14,12.63},
                              {3.21,14.29},{3.21,14.29},{3.21,14.29}};
  RecoveryBudget budget;
  for (const auto & point : points) {
    EXPECT_TRUE(budget.consume(std::hypot(-58.44-point[0],47.65-point[1]),6));
  }
  // With no further progress, repeated failures still exhaust this budget.
  for (int i=0; i<6; ++i) {budget.consume(100.,6);}
  EXPECT_FALSE(budget.consume(100.,6));
  EXPECT_FALSE(budget.consume(std::numeric_limits<double>::infinity(),6));
  RecoveryBudget stationary;
  for (int i=0; i<6; ++i) {EXPECT_TRUE(stationary.consume(40.+(i%2)*.3,6));}
  EXPECT_FALSE(stationary.consume(40.,6));
}

TEST(Recovery, RerunsPlannerAfterWaitAndStopsAtUnclearedBlockage)
{
  auto board = BT::Blackboard::create();
  auto clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  auto tf = std::make_shared<tf2_ros::Buffer>(clock);
  geometry_msgs::msg::TransformStamped robot;
  robot.header.frame_id = "map";
  robot.child_frame_id = "base_link";
  robot.transform.rotation.w = 1.;
  ASSERT_TRUE(tf->setTransform(robot, "field_replay", true));
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 20.;
  board->set("tf_buffer", tf);
  board->set("goal", goal);
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<RecoverWithProgress>("RecoverWithProgress");
  int waits = 0;
  factory.registerSimpleCondition("Blocked", [](BT::TreeNode &) {return BT::NodeStatus::FAILURE;});
  factory.registerSimpleAction("Replan", [&](BT::TreeNode &) {++waits;return BT::NodeStatus::SUCCESS;});
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>"
    "<RecoverWithProgress goal='{goal}' number_of_retries='2'><Blocked/><Replan/>"
    "</RecoverWithProgress></BehaviorTree></root>", board);
  for (int tick=0; tick<4; ++tick) {ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);}
  EXPECT_EQ(waits, 2);
  robot.transform.translation.x = 3.;
  ASSERT_TRUE(tf->setTransform(robot, "field_replay", true));
  for (int tick=0; tick<4; ++tick) {ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);}
  EXPECT_EQ(waits, 4);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST(TransitGuide, RetiresOffsetApproachButKeepsObservationSuffix)
{
  geometry_msgs::msg::PoseStamped robot;
  robot.header.frame_id = "map";
  robot.pose.position.x = -0.98;
  robot.pose.position.y = 4.18;
  auto guide = robot;
  guide.pose.position.x = -.75;
  guide.pose.position.y = 3.86;
  Waypoints goals{guide, guide};
  trimTransitGuides(goals, 1, robot);
  ASSERT_EQ(goals.size(), 1u);
  trimTransitGuides(goals, 1, robot);
  EXPECT_EQ(goals.size(), 1u);
}

TEST(TransitGuide, LiveCandidateRejectsLongReverseBeforeNextGuide)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  geometry_msgs::msg::PoseStamped point;
  point.header = path.header;
  point.pose.orientation.w = 1.0;
  path.poses.push_back(point);
  point.pose.position.x = -2.0;
  path.poses.push_back(point);
  EXPECT_TRUE(shortReverseToGuide(path, point, 2.0));
  point.pose.position.x = -2.3;
  path.poses.push_back(point);
  EXPECT_FALSE(shortReverseToGuide(path, point, 2.0));
}
