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

#ifndef NAV2_RMF_GRAPH_FILE_LOADER__RMF_GRAPH_FILE_LOADER_HPP_
#define NAV2_RMF_GRAPH_FILE_LOADER__RMF_GRAPH_FILE_LOADER_HPP_

#include <string>

#include "nav2_route/interfaces/graph_file_loader.hpp"
#include "yaml-cpp/yaml.h"

namespace nav2_route
{

/**
 * @class nav2_route::RmfNavYamlGraphFileLoader
 * @brief Loads nav2_route graphs from RMF nav YAML files (.nav.yaml) exported
 *        by rmf_site_editor (--export-nav). The file format is:
 *
 *   building_name: <name>
 *   levels:
 *     <level_name>:
 *       vertices: [[x, y, {name, ...}], ...]
 *       lanes:    [[from_idx, to_idx, {speed_limit, door_name, ...}], ...]
 *
 *  Vertex indices in lanes are 0-based sequential positions into the vertices
 *  array. Bidirectional lanes are pre-expanded (one entry per direction).
 *  A speed_limit of 0.0 means "no constraint" in the RMF convention and is
 *  stripped from the metadata so DistanceScorer uses its default unit speed.
 */
class RmfNavYamlGraphFileLoader : public GraphFileLoader
{
public:
  RmfNavYamlGraphFileLoader() = default;
  ~RmfNavYamlGraphFileLoader() = default;

  void configure(const nav2_util::LifecycleNode::SharedPtr node) override;

  bool loadGraphFromFile(
    Graph & graph,
    GraphToIDMap & graph_to_id_map,
    std::string filepath) override;

protected:
  bool doesFileExist(const std::string & filepath);
  std::string resolveLevelName(const YAML::Node & levels) const;
  void addNodesToGraph(Graph & graph, const YAML::Node & vertices);
  void addEdgesToGraph(Graph & graph, const YAML::Node & lanes);

  rclcpp::Logger logger_{rclcpp::get_logger("RmfNavYamlGraphFileLoader")};
  std::string name_;
  std::string level_name_;
  std::string frame_id_{"map"};
  /// Coordinate offset applied to every loaded vertex: x_node = x_file + x_offset.
  float x_offset_{0.0f};
  float y_offset_{0.0f};
};

}  // namespace nav2_route

#endif  // NAV2_RMF_GRAPH_FILE_LOADER__RMF_GRAPH_FILE_LOADER_HPP_
