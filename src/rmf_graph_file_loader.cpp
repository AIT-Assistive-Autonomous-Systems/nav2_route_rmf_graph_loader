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

#include <filesystem>
#include <string>
#include <vector>

#include "nav2_core/route_exceptions.hpp"
#include "nav2_rmf_graph_file_loader/rmf_graph_file_loader.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_route
{
namespace
{

std::any yamlScalarToAny(const YAML::Node & node)
{
  // Try numeric types before bool: YAML 1.2 integers like 0/1 must not be
  // coerced to false/true by an eager bool conversion.
  int i;
  if (YAML::convert<int>::decode(node, i)) {return i;}
  float f;
  if (YAML::convert<float>::decode(node, f)) {return f;}
  bool b;
  if (YAML::convert<bool>::decode(node, b)) {return b;}
  return node.Scalar();
}

void appendMetadata(const YAML::Node & node, Metadata & metadata)
{
  if (!node || !node.IsMap()) {
    return;
  }

  for (const auto & kv : node) {
    const auto key = kv.first.as<std::string>();
    const auto value = kv.second;

    if (value.IsMap()) {
      Metadata nested;
      appendMetadata(value, nested);
      metadata.setValue(key, nested);
    } else if (value.IsSequence()) {
      std::vector<std::any> array;
      array.reserve(value.size());
      for (const auto & item : value) {
        if (item.IsScalar()) {
          array.push_back(yamlScalarToAny(item));
        }
      }
      metadata.setValue(key, array);
    } else if (value.IsScalar()) {
      auto scalar = yamlScalarToAny(value);
      metadata.setValue(key, scalar);
    }
  }
}

}  // namespace

void RmfNavYamlGraphFileLoader::configure(const nav2_util::LifecycleNode::SharedPtr node)
{
  logger_ = node->get_logger();

  name_ = node->has_parameter("graph_file_loader") ?
    node->get_parameter("graph_file_loader").as_string() : "";

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".level", rclcpp::ParameterValue(std::string("")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".frame_id", rclcpp::ParameterValue(std::string("map")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".origin_x", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".origin_y", rclcpp::ParameterValue(0.0));

  level_name_ = node->get_parameter(name_ + ".level").as_string();
  frame_id_   = node->get_parameter(name_ + ".frame_id").as_string();
  if (frame_id_.empty()) {
    frame_id_ = "map";
  }
  x_offset_ = static_cast<float>(node->get_parameter(name_ + ".origin_x").as_double());
  y_offset_ = static_cast<float>(node->get_parameter(name_ + ".origin_y").as_double());
  if (x_offset_ != 0.0f || y_offset_ != 0.0f) {
    RCLCPP_INFO(
      logger_, "RMF graph coordinate offset: (%.4f, %.4f)", x_offset_, y_offset_);
  }
}

bool RmfNavYamlGraphFileLoader::loadGraphFromFile(
  Graph & graph,
  GraphToIDMap & graph_to_id_map,
  std::string filepath)
{
  if (!doesFileExist(filepath)) {
    RCLCPP_ERROR(logger_, "The filepath %s does not exist", filepath.c_str());
    return false;
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(filepath);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(logger_, "Failed to parse %s: %s", filepath.c_str(), ex.what());
    return false;
  }

  if (const auto building_name = root["building_name"]; building_name.IsScalar()) {
    RCLCPP_INFO(logger_, "Loading nav graph for building: %s", building_name.Scalar().c_str());
  }

  const auto levels = root["levels"];
  if (!levels.IsMap() || levels.size() == 0) {
    RCLCPP_ERROR(logger_, "RMF nav graph file has no levels: %s", filepath.c_str());
    return false;
  }

  const auto resolved_level = resolveLevelName(levels);
  if (resolved_level.empty()) {
    RCLCPP_ERROR(logger_, "Unable to resolve RMF graph level in %s", filepath.c_str());
    return false;
  }

  const auto level_data = levels[resolved_level];
  const auto vertices = level_data["vertices"];
  const auto lanes = level_data["lanes"];

  if (!vertices.IsSequence() || vertices.size() == 0) {
    RCLCPP_ERROR(
      logger_, "RMF nav graph level [%s] has no vertices", resolved_level.c_str());
    return false;
  }
  if (!lanes.IsSequence() || lanes.size() == 0) {
    RCLCPP_ERROR(logger_, "RMF nav graph level [%s] has no lanes", resolved_level.c_str());
    return false;
  }

  const auto n = vertices.size();
  graph.resize(n);
  addNodesToGraph(graph, vertices);
  for (std::size_t i = 0; i < n; ++i) {
    graph_to_id_map[static_cast<unsigned int>(i)] = static_cast<unsigned int>(i);
  }
  addEdgesToGraph(graph, lanes);
  return true;
}

bool RmfNavYamlGraphFileLoader::doesFileExist(const std::string & filepath)
{
  return std::filesystem::exists(filepath);
}

std::string RmfNavYamlGraphFileLoader::resolveLevelName(const YAML::Node & levels) const
{
  if (!level_name_.empty()) {
    if (!levels[level_name_].IsDefined()) {
      RCLCPP_ERROR(logger_, "Requested RMF level [%s] not found", level_name_.c_str());
      return {};
    }
    return level_name_;
  }

  if (levels.size() == 1) {
    return levels.begin()->first.as<std::string>();
  }

  RCLCPP_ERROR(
    logger_, "Multiple RMF levels present, set route_server.rmf_graph_level parameter.");
  return {};
}

void RmfNavYamlGraphFileLoader::addNodesToGraph(
  Graph & graph,
  const YAML::Node & vertices)
{
  for (std::size_t idx = 0; idx < vertices.size(); ++idx) {
    const auto vertex = vertices[idx];
    if (!vertex.IsSequence() || vertex.size() < 2) {
      throw nav2_core::NoValidGraph("Invalid vertex in RMF nav graph");
    }

    auto & node = graph[idx];
    node.nodeid = static_cast<unsigned int>(idx);
    node.coords.frame_id = frame_id_;
    node.coords.x = vertex[0].as<float>() + x_offset_;
    node.coords.y = vertex[1].as<float>() + y_offset_;

    if (vertex.size() > 2) {
      appendMetadata(vertex[2], node.metadata);
    }
  }
}

void RmfNavYamlGraphFileLoader::addEdgesToGraph(
  Graph & graph,
  const YAML::Node & lanes)
{
  for (std::size_t lane_idx = 0; lane_idx < lanes.size(); ++lane_idx) {
    const auto lane = lanes[lane_idx];
    if (!lane.IsSequence() || lane.size() < 2) {
      throw nav2_core::NoValidGraph("Invalid lane in RMF nav graph");
    }

    const auto start_idx = lane[0].as<std::size_t>();
    const auto end_idx = lane[1].as<std::size_t>();

    if (start_idx >= graph.size()) {
      throw nav2_core::NoValidGraph("Lane start index out of range");
    }
    if (end_idx >= graph.size()) {
      throw nav2_core::NoValidGraph("Lane end index out of range");
    }

    EdgeCost edge_cost;
    Metadata metadata;
    if (lane.size() > 2) {
      const auto props = lane[2];
      if (props.IsMap()) {
        appendMetadata(props, metadata);
        if (const auto cost = props["cost"]; cost && cost.IsScalar()) {
          edge_cost.cost = cost.as<float>();
        }
        // rmf_site_editor exports speed_limit=0.0 to mean "no constraint".
        // Remove it so DistanceScorer uses its default unit speed instead of
        // computing cost=distance/0=+inf which breaks Dijkstra traversal.
        if (const auto sl = props["speed_limit"]; sl && sl.IsScalar() && sl.as<float>() <= 0.0f) {
          metadata.data.erase("speed_limit");
        }
      }
    }

    graph[start_idx].addEdge(
      edge_cost, &graph[end_idx], static_cast<unsigned int>(lane_idx), metadata, {});
  }
}

}  // namespace nav2_route

PLUGINLIB_EXPORT_CLASS(nav2_route::RmfNavYamlGraphFileLoader, nav2_route::GraphFileLoader)
