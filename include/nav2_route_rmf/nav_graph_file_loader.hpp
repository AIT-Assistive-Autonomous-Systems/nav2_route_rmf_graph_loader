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

#ifndef NAV2_ROUTE_RMF__NAV_GRAPH_FILE_LOADER_HPP_
#define NAV2_ROUTE_RMF__NAV_GRAPH_FILE_LOADER_HPP_

#include <string>

#include "nav2_route/interfaces/graph_file_loader.hpp"

namespace nav2_route_rmf
{

/**
 * @class nav2_route_rmf::NavGraphFileLoader
 * @brief Loads nav2_route graphs from RMF nav YAML files (.nav.yaml) exported
 *        by rmf_site_editor (--export-nav). The file format is:
 *
 *   building_name: <name>
 *   levels:
 *     <level_name>:
 *       vertices: [[x, y, {name, ...}], ...]
 *       lanes:    [[from_idx, to_idx, {speed_limit, door_name, ...}], ...]
 *
 * Vertex indices in lanes are 0-based positions into the vertices array.
 * Bidirectional lanes are pre-expanded, one entry per direction.
 *
 * The same file is the graph RMF's fleet adapter plans on, so it is kept
 * sparse: rmf_traffic's planning cost grows steeply with lane count. Nav2 wants
 * the opposite, because an edge is the unit it blocks, reroutes around and
 * closes -- on a kilometre-long edge, one obstacle takes out a kilometre of
 * road. So this loader can re-insert the intermediate nodes itself, up to the
 * configured target_node_spacing. That is opt-in: the default loads the file's
 * lanes edge for edge, and a positive target_node_spacing turns splitting on. The
 * inserted points are linear interpolations of the lane they split, so the
 * route geometry is the file's geometry.
 *
 * Sub-edges get unique edge ids -- CollisionMonitor advances its look-ahead by
 * searching the route for the current edge id and stalls on duplicates -- and
 * record the lane they came from under lane_id_key, which is what
 * DynamicLanesScorer closes on.
 *
 * Parameters are scoped under the plugin's instance name, like every other
 * nav2 plugin's. GraphFileLoader::configure() is not handed that name the way
 * EdgeCostFunction::configure() is, so it is read back out of route_server's
 * own graph_file_loader parameter, which names this instance and is declared
 * before configure() runs.
 */
class NavGraphFileLoader : public nav2_route::GraphFileLoader
{
public:
  NavGraphFileLoader() = default;
  ~NavGraphFileLoader() = default;

  void configure(const nav2_util::LifecycleNode::SharedPtr node) override;

  /**
   * @brief Load, densify and emit the graph.
   *
   * Never throws: every failure -- missing file, unparsable YAML, malformed
   * graph, node spacing coarser than asked for -- is logged once as an error
   * and reported as a false return, which is what route_server acts on.
   */
  bool loadGraphFromFile(
    nav2_route::Graph & graph,
    nav2_route::GraphToIDMap & graph_to_id_map,
    std::string filepath) override;

protected:
  rclcpp::Logger logger_{rclcpp::get_logger("NavGraphFileLoader")};
  /// This plugin's instance name, and so the scope its parameters are read from.
  std::string name_;
  std::string level_name_;
  std::string frame_id_{"map"};
  /// Coordinate offset applied to every loaded vertex: x_node = x_file + origin_x.
  float x_offset_{0.0f};
  float y_offset_{0.0f};
  /// Maximum node spacing in metres; <= 0 loads the file's lanes unsplit.
  float target_node_spacing_{0.0f};
};

}  // namespace nav2_route_rmf

#endif  // NAV2_ROUTE_RMF__NAV_GRAPH_FILE_LOADER_HPP_
