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

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav2_msgs/srv/dynamic_edges.hpp"
#include "nav2_route_rmf/lane_id.hpp"
#include "nav2_route/edge_scorer.hpp"
#include "nav2_util/node_thread.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/service_client.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

using namespace nav2_route;  // NOLINT
using nav2_route_rmf::lane_id_key;
using DynamicEdges = nav2_msgs::srv::DynamicEdges;

namespace
{

/// The scorer under test, loaded through pluginlib exactly as route_server does.
class ScorerFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>("route_server");
    node_thread_ = std::make_unique<nav2_util::NodeThread>(node_);
    client_node_ = std::make_shared<rclcpp::Node>("closure_scorer_test_client");

    // Configured under the name DynamicEdgesScorer, as route_server is: the
    // service path follows the instance name, and that is the path the fleet
    // adapter's closure forwarder calls.
    node_->declare_parameter(
      "edge_cost_functions",
      rclcpp::ParameterValue(std::vector<std::string>{"DynamicEdgesScorer"}));
    nav2_util::declare_parameter_if_not_declared(
      node_, "DynamicEdgesScorer.plugin",
      rclcpp::ParameterValue(std::string{"nav2_route_rmf::DynamicLanesScorer"}));

    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_subscriber;
    scorer_ = std::make_unique<EdgeScorer>(node_, tf_buffer, costmap_subscriber);
    ASSERT_EQ(scorer_->numPlugins(), 1u);
  }

  void TearDown() override
  {
    scorer_.reset();
    node_thread_.reset();
  }

  /// Send a closure request over the same service the fleet adapter calls.
  /// Lane ids are uint16 on the wire, as nav2_msgs/srv/DynamicEdges declares.
  void adjust_lanes(
    const std::vector<uint16_t> & close,
    const std::vector<uint16_t> & open,
    const std::vector<std::pair<uint16_t, float>> & adjust = {})
  {
    // The wire name is the one DynamicEdgesScorer used, so Nav2RouteSync is
    // unchanged by the swap.
    nav2_util::ServiceClient<DynamicEdges> client(
      "route_server/DynamicEdgesScorer/adjust_edges", client_node_);
    auto req = std::make_shared<DynamicEdges::Request>();
    req->closed_edges = close;
    req->opened_edges = open;
    req->adjust_edges.resize(adjust.size());
    for (std::size_t i = 0; i < adjust.size(); ++i) {
      req->adjust_edges[i].edgeid = adjust[i].first;
      req->adjust_edges[i].cost = adjust[i].second;
    }
    auto resp = client.invoke(req, std::chrono::seconds(1));
    ASSERT_TRUE(resp->success);
  }

  /// An edge of `lane` whose own id is `edgeid`, as the loader builds them.
  DirectionalEdge sub_edge(unsigned int edgeid, unsigned int lane)
  {
    DirectionalEdge edge;
    edge.edgeid = edgeid;
    edge.start = &start_node_;
    edge.end = &end_node_;
    edge.metadata.setValue(lane_id_key, lane);
    return edge;
  }

  /// An edge from a graph that was not densified at load time.
  DirectionalEdge plain_edge(unsigned int edgeid)
  {
    DirectionalEdge edge;
    edge.edgeid = edgeid;
    edge.start = &start_node_;
    edge.end = &end_node_;
    return edge;
  }

  bool score(DirectionalEdge & edge, float & cost)
  {
    // The scorer decides on the edge alone; the request is not consulted.
    RouteRequest route_request;
    route_request.start_nodeid = 0u;
    route_request.goal_nodeid = 0u;
    route_request.use_poses = false;
    const EdgeType edge_type = EdgeType::NONE;
    return scorer_->score(&edge, route_request, edge_type, cost);
  }

  nav2_util::LifecycleNode::SharedPtr node_;
  std::unique_ptr<nav2_util::NodeThread> node_thread_;
  rclcpp::Node::SharedPtr client_node_;
  std::unique_ptr<EdgeScorer> scorer_;
  Node start_node_, end_node_;
};

}  // namespace

TEST_F(ScorerFixture, closing_a_lane_refuses_every_sub_edge_of_it)
{
  // Lane 7 was split into three sub-edges with distinct edge ids.
  auto first = sub_edge(3000u, 7u);
  auto second = sub_edge(3001u, 7u);
  auto third = sub_edge(3002u, 7u);
  auto other_lane = sub_edge(8u, 8u);

  adjust_lanes({7u}, {});

  float cost = 0.0f;
  EXPECT_FALSE(score(first, cost));
  EXPECT_FALSE(score(second, cost));
  EXPECT_FALSE(score(third, cost));
  EXPECT_TRUE(score(other_lane, cost));
}

TEST_F(ScorerFixture, reopening_a_lane_restores_every_sub_edge_of_it)
{
  auto first = sub_edge(3000u, 7u);
  auto second = sub_edge(3001u, 7u);

  adjust_lanes({7u}, {});
  adjust_lanes({}, {7u});

  float cost = 0.0f;
  EXPECT_TRUE(score(first, cost));
  EXPECT_TRUE(score(second, cost));
}

TEST_F(ScorerFixture, an_edge_without_lane_metadata_is_matched_on_its_own_id)
{
  // A graph loaded with densification disabled still closes correctly.
  auto closed = plain_edge(7u);
  auto open = plain_edge(3001u);

  adjust_lanes({7u}, {});

  float cost = 0.0f;
  EXPECT_FALSE(score(closed, cost));
  EXPECT_TRUE(score(open, cost));
}

TEST_F(ScorerFixture, cost_adjustments_apply_on_the_lane_key)
{
  auto first = sub_edge(3000u, 7u);
  auto second = sub_edge(3001u, 7u);
  auto other_lane = sub_edge(8u, 8u);

  adjust_lanes({}, {}, {{7u, 42.0f}});

  float cost = -1.0f;
  EXPECT_TRUE(score(first, cost));
  EXPECT_FLOAT_EQ(cost, 42.0f);

  cost = -1.0f;
  EXPECT_TRUE(score(second, cost));
  EXPECT_FLOAT_EQ(cost, 42.0f);

  // An unadjusted lane contributes nothing: EdgeScorer sums plugin scores from 0.
  cost = -1.0f;
  EXPECT_TRUE(score(other_lane, cost));
  EXPECT_FLOAT_EQ(cost, 0.0f);
}

TEST_F(ScorerFixture, a_lane_id_stored_as_a_signed_int_is_still_matched)
{
  // Metadata read straight from a graph file arrives as int, not unsigned int.
  DirectionalEdge edge;
  edge.edgeid = 3001u;
  edge.start = &start_node_;
  edge.end = &end_node_;
  int lane = 7;
  edge.metadata.setValue(lane_id_key, lane);

  adjust_lanes({7u}, {});

  float cost = 0.0f;
  EXPECT_FALSE(score(edge, cost));
}
