// Copyright 2026 AIT Austrian Institute of Technology GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "nav2_route/edge_scorer.hpp"
#include "nav2_route/interfaces/graph_file_loader.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_loader.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

using namespace nav2_route;  // NOLINT

/**
 * The one place this is explained. DynamicLanesScorer reimplements
 * DynamicEdgesScorer instead of deriving from it, and CMakeLists.txt takes
 * nav2_route's headers without its libraries. Both are because of this test.
 *
 * class_loader registers a plugin by asking which library it is "currently
 * loading" at the moment the PLUGINLIB_EXPORT_CLASS static initialiser runs,
 * and later refuses to hand out a class its bookkeeping files under a library
 * other than the one being asked. route_server loads the graph before it builds
 * its scorers, so this library is the one class_loader is loading first, and
 * anything this library carries a DT_NEEDED on comes in with it. nav2_route's
 * edge_scorers then has DistanceScorer and the rest of the stock set filed
 * under this library instead of its own, and asking edge_scorers for
 * DistanceScorer afterwards fails: route_server never configures.
 *
 * Verified to reproduce, not inherited folklore: with the scorer written as
 * `class DynamicLanesScorer : public DynamicEdgesScorer` this test failed with
 * "MultiLibraryClassLoader: Could not create object of class type
 * nav2_route::DistanceScorer as no factory exists for it", against nav2_route
 * 1.3.11, pluginlib 5.4.2 and class_loader 2.7.0 on ROS 2 Jazzy. Deriving costs
 * one link; that link costs the whole stock scorer set.
 *
 * This lives in its own executable on purpose. Sharing a process with the other
 * suites would let one of them load edge_scorers first and hide the fault.
 */
TEST(PluginLoadOrder, the_graph_loader_does_not_shadow_the_stock_edge_scorers)
{
  // Loading the graph first is what route_server does, and it is what puts this
  // library into the process ahead of edge_scorers.
  pluginlib::ClassLoader<GraphFileLoader> graph_loader(
    "nav2_route", "nav2_route::GraphFileLoader");
  auto file_loader = graph_loader.createSharedInstance(
    "nav2_route_rmf::NavGraphFileLoader");
  ASSERT_NE(file_loader, nullptr);

  auto node = std::make_shared<nav2_util::LifecycleNode>("route_server");

  // The scorer chain as a deployment configures it: a stock scorer first, then
  // this package's closure scorer under the stock instance name.
  node->declare_parameter(
    "edge_cost_functions",
    rclcpp::ParameterValue(
      std::vector<std::string>{"DistanceScorer", "DynamicEdgesScorer"}));
  nav2_util::declare_parameter_if_not_declared(
    node, "DistanceScorer.plugin",
    rclcpp::ParameterValue(std::string{"nav2_route::DistanceScorer"}));
  nav2_util::declare_parameter_if_not_declared(
    node, "DynamicEdgesScorer.plugin",
    rclcpp::ParameterValue(std::string{"nav2_route_rmf::DynamicLanesScorer"}));

  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_subscriber;

  std::unique_ptr<EdgeScorer> scorer;
  ASSERT_NO_THROW(
    scorer = std::make_unique<EdgeScorer>(node, tf_buffer, costmap_subscriber));
  EXPECT_EQ(scorer->numPlugins(), 2u);
}
