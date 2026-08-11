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

#ifndef NAV2_ROUTE_RMF__DYNAMIC_LANES_SCORER_HPP_
#define NAV2_ROUTE_RMF__DYNAMIC_LANES_SCORER_HPP_

#include <memory>
#include <set>
#include <string>
#include <unordered_map>

#include "nav2_msgs/srv/dynamic_edges.hpp"
#include "nav2_route/interfaces/edge_cost_function.hpp"
#include "nav2_util/lifecycle_node.hpp"

namespace nav2_route_rmf
{

/**
 * @class nav2_route_rmf::DynamicLanesScorer
 * @brief What DynamicEdgesScorer does, keyed on the originating RMF lane
 *        instead of the Nav2 edge id.
 *
 * NavGraphFileLoader splits each RMF lane into several Nav2 edges with
 * distinct edge ids, so closures published in RMF lane indices no longer line
 * up with edge ids one to one. Scoring an edge on the lane_id_key metadata
 * it carries closes every piece of a lane together. The loader stamps that key
 * whether or not it densifies, so one closure addresses the same road at any
 * interval. An edge without the key -- one from another graph loader -- falls
 * back to its own edge id and behaves exactly as DynamicEdgesScorer does.
 *
 * The service, its request shape and its name are DynamicEdgesScorer's. The
 * name follows the plugin instance name, so configuring this class under the
 * name DynamicEdgesScorer leaves the fleet-adapter-side closure forwarder
 * addressing exactly the service it always did.
 *
 * This reimplements DynamicEdgesScorer rather than deriving from it, and must
 * keep doing so: deriving links nav2_route's edge_scorers into this library and
 * stops route_server loading the stock scorers at all. test/
 * test_plugin_load_order.cpp explains why, and fails if the link comes back.
 */
class DynamicLanesScorer : public nav2_route::EdgeCostFunction
{
public:
  DynamicLanesScorer() = default;
  ~DynamicLanesScorer() override = default;

  /**
   * @brief Configure, and expose the lane adjustment service
   */
  void configure(
    const nav2_util::LifecycleNode::SharedPtr node,
    const std::shared_ptr<tf2_ros::Buffer> tf_buffer,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_subscriber,
    const std::string & name) override;

  /**
   * @brief Reject the edge if the lane it came from is closed, and apply that
   *        lane's dynamic penalty if one is set.
   * @return bool if this edge is open to traverse
   */
  bool score(
    const nav2_route::EdgePtr edge, const nav2_route::RouteRequest & route_request,
    const nav2_route::EdgeType & edge_type, float & cost) override;

  /**
   * @brief Get name of the plugin for parameter scope mapping
   * @return Name
   */
  std::string getName() override;

  /**
   * @brief Service callback opening, closing and repricing RMF lanes
   *
   * The request is DynamicEdges, so its fields are spelled in edges. Every id
   * in it is read as an RMF lane.
   */
  void adjust_lanes_cb(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav2_msgs::srv::DynamicEdges::Request> request,
    std::shared_ptr<nav2_msgs::srv::DynamicEdges::Response> response);

protected:
  rclcpp::Logger logger_{rclcpp::get_logger("DynamicLanesScorer")};
  std::string name_;
  std::set<unsigned int> closed_lanes_;
  std::unordered_map<unsigned int, float> lane_penalties_;
  rclcpp::Service<nav2_msgs::srv::DynamicEdges>::SharedPtr service_;
};

}  // namespace nav2_route_rmf

#endif  // NAV2_ROUTE_RMF__DYNAMIC_LANES_SCORER_HPP_
