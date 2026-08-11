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

#include "nav2_route_rmf/dynamic_lanes_scorer.hpp"

#include <memory>
#include <string>

#include "nav2_route_rmf/lane_id.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_route_rmf
{

void DynamicLanesScorer::configure(
  const nav2_util::LifecycleNode::SharedPtr node,
  const std::shared_ptr<tf2_ros::Buffer>/* tf_buffer */,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber>/* costmap_subscriber */,
  const std::string & name)
{
  name_ = name;
  logger_ = node->get_logger();

  // The path DynamicEdgesScorer would serve under the same instance name, so
  // the fleet adapter's closure forwarder needs no change to address it.
  service_ = node->create_service<nav2_msgs::srv::DynamicEdges>(
    std::string(node->get_name()) + "/" + getName() + "/adjust_edges",
    std::bind(
      &DynamicLanesScorer::adjust_lanes_cb, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  closed_lanes_.clear();
  lane_penalties_.clear();
}

void DynamicLanesScorer::adjust_lanes_cb(
  const std::shared_ptr<rmw_request_id_t>/* request_header */,
  const std::shared_ptr<nav2_msgs::srv::DynamicEdges::Request> request,
  std::shared_ptr<nav2_msgs::srv::DynamicEdges::Response> response)
{
  for (const unsigned int lane : request->closed_edges) {
    closed_lanes_.insert(lane);
  }

  for (const unsigned int lane : request->opened_edges) {
    closed_lanes_.erase(lane);
  }

  for (const auto & lane : request->adjust_edges) {
    lane_penalties_[lane.edgeid] = lane.cost;
  }

  RCLCPP_INFO(
    logger_, "%zu RMF lanes closed, %zu repriced.",
    closed_lanes_.size(), lane_penalties_.size());
  response->success = true;
}

bool DynamicLanesScorer::score(
  const nav2_route::EdgePtr edge,
  const nav2_route::RouteRequest & /* route_request */,
  const nav2_route::EdgeType & /* edge_type */,
  float & cost)
{
  // The sets are filled from the wire in RMF lane ids, so they are looked up on
  // the lane this edge came from, not on the edge itself.
  const auto lane = laneOf(edge);

  if (closed_lanes_.find(lane) != closed_lanes_.end()) {
    return false;
  }

  if (const auto penalty = lane_penalties_.find(lane); penalty != lane_penalties_.end()) {
    cost = penalty->second;
  }

  return true;
}

std::string DynamicLanesScorer::getName()
{
  return name_;
}

}  // namespace nav2_route_rmf

PLUGINLIB_EXPORT_CLASS(
  nav2_route_rmf::DynamicLanesScorer, nav2_route::EdgeCostFunction)
