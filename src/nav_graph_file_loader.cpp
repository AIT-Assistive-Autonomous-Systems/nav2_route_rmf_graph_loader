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

#include <algorithm>
#include <any>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "nav2_core/route_exceptions.hpp"
#include "nav2_route_rmf/nav_graph_file_loader.hpp"
#include "nav2_route_rmf/lane_id.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "yaml-cpp/yaml.h"

namespace nav2_route_rmf
{
namespace
{

/// A vertex of the file, with the coordinate offsets already applied.
struct Vertex
{
  float x{0.0f};
  float y{0.0f};
  nav2_route::Metadata metadata;
};

/// A lane of the file, with its properties already decoded.
struct Lane
{
  std::size_t start{0};
  std::size_t end{0};
  nav2_route::EdgeCost cost;
  nav2_route::Metadata metadata;
};

/// One level of a .nav.yaml, parsed once. Nothing downstream reads YAML again.
struct RmfGraph
{
  std::vector<Vertex> vertices;
  std::vector<Lane> lanes;
};

/// The graph after densification: the nodes to emit, and the chain of node
/// indices each lane runs through -- {start, end} when it was not split.
struct DenseGraph
{
  std::vector<Vertex> nodes;
  std::vector<std::vector<std::size_t>> chains;
};

std::any yaml_scalar_to_any(const YAML::Node & node)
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

void append_metadata(const YAML::Node & node, nav2_route::Metadata & metadata)
{
  if (!node || !node.IsMap()) {
    return;
  }

  for (const auto & kv : node) {
    const auto key = kv.first.as<std::string>();
    const auto value = kv.second;

    if (value.IsMap()) {
      nav2_route::Metadata nested;
      append_metadata(value, nested);
      metadata.setValue(key, nested);
    } else if (value.IsSequence()) {
      std::vector<std::any> array;
      array.reserve(value.size());
      for (const auto & item : value) {
        if (item.IsScalar()) {
          array.push_back(yaml_scalar_to_any(item));
        }
      }
      metadata.setValue(key, array);
    } else if (value.IsScalar()) {
      auto scalar = yaml_scalar_to_any(value);
      metadata.setValue(key, scalar);
    }
  }
}

/// @brief Name the level to load: the requested one, or the only one there is.
std::string resolve_level(const YAML::Node & levels, const std::string & requested)
{
  if (requested.empty()) {
    if (levels.size() > 1) {
      throw nav2_core::NoValidGraph(
              "multiple levels present, name one in the loader's level parameter");
    }
    return levels.begin()->first.as<std::string>();
  }

  if (!levels[requested].IsDefined()) {
    throw nav2_core::NoValidGraph("level [" + requested + "] not found");
  }
  return requested;
}

/// @brief Read the file's vertices and lanes into plain structs, once.
RmfGraph parse(
  const YAML::Node & root, const std::string & level_name, float x_offset, float y_offset)
{
  const auto levels = root["levels"];
  if (!levels.IsMap() || levels.size() == 0) {
    throw nav2_core::NoValidGraph("no levels");
  }

  const auto level = levels[resolve_level(levels, level_name)];
  const auto vertices = level["vertices"];
  const auto lanes = level["lanes"];
  if (!vertices.IsSequence() || vertices.size() == 0) {
    throw nav2_core::NoValidGraph("level has no vertices");
  }
  if (!lanes.IsSequence() || lanes.size() == 0) {
    throw nav2_core::NoValidGraph("level has no lanes");
  }

  RmfGraph rmf;

  rmf.vertices.reserve(vertices.size());
  for (const auto & vertex : vertices) {
    if (!vertex.IsSequence() || vertex.size() < 2) {
      throw nav2_core::NoValidGraph("invalid vertex");
    }
    Vertex parsed;
    parsed.x = vertex[0].as<float>() + x_offset;
    parsed.y = vertex[1].as<float>() + y_offset;
    if (vertex.size() > 2) {
      append_metadata(vertex[2], parsed.metadata);
    }
    rmf.vertices.push_back(std::move(parsed));
  }

  rmf.lanes.reserve(lanes.size());
  for (std::size_t lane_idx = 0; lane_idx < lanes.size(); ++lane_idx) {
    const auto lane = lanes[lane_idx];
    if (!lane.IsSequence() || lane.size() < 2) {
      throw nav2_core::NoValidGraph("invalid lane " + std::to_string(lane_idx));
    }

    Lane parsed;
    parsed.start = lane[0].as<std::size_t>();
    parsed.end = lane[1].as<std::size_t>();
    if (parsed.start >= rmf.vertices.size() || parsed.end >= rmf.vertices.size()) {
      throw nav2_core::NoValidGraph(
              "lane " + std::to_string(lane_idx) + " names a vertex that does not exist");
    }

    if (const auto props = lane.size() > 2 ? lane[2] : YAML::Node(); props.IsMap()) {
      append_metadata(props, parsed.metadata);
      if (const auto cost = props["cost"]; cost && cost.IsScalar()) {
        parsed.cost.cost = cost.as<float>();
      }
      // rmf_site_editor exports speed_limit 0.0 to mean "no constraint". Drop
      // it, so DistanceScorer uses its default unit speed instead of computing
      // cost = distance / 0 = +inf, which breaks the search.
      if (const auto sl = props["speed_limit"]; sl && sl.IsScalar() && sl.as<float>() <= 0.0f) {
        parsed.metadata.data.erase("speed_limit");
      }
    }

    auto lane_id = static_cast<unsigned int>(lane_idx);
    parsed.metadata.setValue(lane_id_key, lane_id);
    rmf.lanes.push_back(std::move(parsed));
  }

  return rmf;
}

/// @brief The two vertices of a road, ordered, packed into one key.
std::uint64_t road_key(std::size_t a, std::size_t b)
{
  return (static_cast<std::uint64_t>(std::min(a, b)) << 32) | std::max(a, b);
}

/**
 * @brief Split every lane longer than the interval into a chain of node indices.
 *
 * Pure: no node, no logger, no YAML. The mid-points are linear interpolations
 * of the lane they split, so the route geometry stays the file's geometry, and
 * they are appended after the file's vertices so file-derived node ids keep
 * their values. An interval of zero or less leaves every lane unsplit.
 */
DenseGraph densify(const RmfGraph & rmf, float interval)
{
  DenseGraph dense;
  dense.nodes = rmf.vertices;
  dense.chains.reserve(rmf.lanes.size());

  // A road's mid-nodes, keyed on its undirected vertex pair and ordered from
  // the lower-numbered vertex up. A two-way road arrives as two lanes over that
  // one pair; giving them one set of mid-nodes is what lets a robot that has
  // localised onto the road leave it in either direction.
  std::unordered_map<std::uint64_t, std::vector<std::size_t>> mid_nodes;

  for (const auto & lane : rmf.lanes) {
    const auto & start = rmf.vertices[lane.start];
    const auto & end = rmf.vertices[lane.end];
    const auto length = std::hypot(end.x - start.x, end.y - start.y);

    if (interval <= 0.0f || length <= interval) {
      dense.chains.push_back({lane.start, lane.end});
      continue;
    }

    const auto [road, is_new] = mid_nodes.try_emplace(road_key(lane.start, lane.end));
    if (is_new) {
      // Interpolate along the ordered pair, so both directions of the road get
      // the same points in the same places.
      const auto & from = rmf.vertices[std::min(lane.start, lane.end)];
      const auto & to = rmf.vertices[std::max(lane.start, lane.end)];
      const auto sub_edges = static_cast<std::size_t>(std::ceil(length / interval));
      for (std::size_t i = 1; i < sub_edges; ++i) {
        const auto t = static_cast<float>(i) / static_cast<float>(sub_edges);
        road->second.push_back(dense.nodes.size());
        dense.nodes.push_back({from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), {}});
      }
    }

    std::vector<std::size_t> chain{lane.start};
    if (lane.start < lane.end) {
      chain.insert(chain.end(), road->second.begin(), road->second.end());
    } else {
      chain.insert(chain.end(), road->second.rbegin(), road->second.rend());
    }
    chain.push_back(lane.end);
    dense.chains.push_back(std::move(chain));
  }

  return dense;
}

/// @brief The widest node spacing the graph will have, and the lane it is on.
std::pair<float, std::size_t> widest_spacing(const DenseGraph & dense)
{
  float widest = 0.0f;
  std::size_t widest_lane = 0;

  for (std::size_t lane_idx = 0; lane_idx < dense.chains.size(); ++lane_idx) {
    const auto & chain = dense.chains[lane_idx];
    for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
      const auto & from = dense.nodes[chain[i]];
      const auto & to = dense.nodes[chain[i + 1]];
      if (const auto length = std::hypot(to.x - from.x, to.y - from.y); length > widest) {
        widest = length;
        widest_lane = lane_idx;
      }
    }
  }

  return {widest, widest_lane};
}

/// @brief Write the densified graph out as the route graph, sized once.
std::size_t emit(
  const RmfGraph & rmf, const DenseGraph & dense, const std::string & frame_id,
  nav2_route::Graph & graph, nav2_route::GraphToIDMap & graph_to_id_map)
{
  // Edges hold raw pointers into the graph vector, so it reaches its final size
  // before any edge is added.
  graph.resize(dense.nodes.size());
  for (std::size_t i = 0; i < dense.nodes.size(); ++i) {
    auto & node = graph[i];
    node.nodeid = static_cast<unsigned int>(i);
    node.coords.frame_id = frame_id;
    node.coords.x = dense.nodes[i].x;
    node.coords.y = dense.nodes[i].y;
    node.metadata = dense.nodes[i].metadata;
    graph_to_id_map[node.nodeid] = static_cast<unsigned int>(i);
  }

  // An unsplit lane keeps its lane index as its edge id, so a graph loaded
  // without densification is edge-for-edge the file. Sub-edges take fresh ids
  // from past the file's lane range -- none may reuse the lane's own id, or
  // CollisionMonitor's look-ahead search stalls on the duplicate.
  auto next_edge_id = static_cast<unsigned int>(rmf.lanes.size());
  std::size_t edges = 0;

  for (std::size_t lane_idx = 0; lane_idx < rmf.lanes.size(); ++lane_idx) {
    const auto & lane = rmf.lanes[lane_idx];
    const auto & chain = dense.chains[lane_idx];
    auto cost = lane.cost;  // addEdge takes EdgeCost by non-const reference.
    for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
      const auto edge_id =
        chain.size() == 2 ? static_cast<unsigned int>(lane_idx) : next_edge_id++;
      graph[chain[i]].addEdge(cost, &graph[chain[i + 1]], edge_id, lane.metadata, {});
      edges++;
    }
  }

  return edges;
}

}  // namespace

void NavGraphFileLoader::configure(const nav2_util::LifecycleNode::SharedPtr node)
{
  logger_ = node->get_logger();

  // route_server names this instance in graph_file_loader and declares it before
  // calling configure(), so reading it back is what lets the parameters below be
  // scoped by instance name like every other nav2 plugin's. The default is only
  // reached when the loader is constructed outside route_server.
  nav2_util::declare_parameter_if_not_declared(
    node, "graph_file_loader", rclcpp::ParameterValue(std::string("NavGraphFileLoader")));
  name_ = node->get_parameter("graph_file_loader").as_string();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".level", rclcpp::ParameterValue(std::string("")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".frame_id", rclcpp::ParameterValue(std::string("map")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".origin_x", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".origin_y", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".target_node_spacing", rclcpp::ParameterValue(0.0));

  level_name_ = node->get_parameter(name_ + ".level").as_string();
  frame_id_ = node->get_parameter(name_ + ".frame_id").as_string();
  if (frame_id_.empty()) {
    frame_id_ = "map";
  }
  x_offset_ = static_cast<float>(node->get_parameter(name_ + ".origin_x").as_double());
  y_offset_ = static_cast<float>(node->get_parameter(name_ + ".origin_y").as_double());
  target_node_spacing_ =
    static_cast<float>(node->get_parameter(name_ + ".target_node_spacing").as_double());

  if (x_offset_ != 0.0f || y_offset_ != 0.0f) {
    RCLCPP_INFO(
      logger_, "RMF graph coordinate offset: (%.4f, %.4f)", x_offset_, y_offset_);
  }
}

bool NavGraphFileLoader::loadGraphFromFile(
  nav2_route::Graph & graph,
  nav2_route::GraphToIDMap & graph_to_id_map,
  std::string filepath)
{
  try {
    if (!std::filesystem::exists(filepath)) {
      throw nav2_core::NoValidGraph("file does not exist");
    }
    const auto root = YAML::LoadFile(filepath);
    if (const auto building_name = root["building_name"]; building_name.IsScalar()) {
      RCLCPP_INFO(logger_, "Loading nav graph for building: %s", building_name.Scalar().c_str());
    }
    const auto rmf = parse(root, level_name_, x_offset_, y_offset_);

    const auto dense = densify(rmf, target_node_spacing_);
    const auto [widest, widest_lane] = widest_spacing(dense);

    // An invariant check, not a configuration check: densify() splits each lane
    // into ceil(length / interval) pieces, so no correct run can trip this. It is
    // kept because the alternative way to learn that densify() has regressed is a
    // navigation cancel in the field. The 0.1% margin is for float accumulation
    // over a long lane, not slack on the requirement.
    if (target_node_spacing_ > 0.0f && widest > target_node_spacing_ * 1.001f) {
      RCLCPP_ERROR(
        logger_,
        "Failed to load %s: lane %zu spans %.2f m, over the %.2f m %s.target_node_spacing",
        filepath.c_str(), widest_lane, static_cast<double>(widest),
        static_cast<double>(target_node_spacing_), name_.c_str());
      return false;
    }

    const auto edges = emit(rmf, dense, frame_id_, graph, graph_to_id_map);
    RCLCPP_INFO(
      logger_,
      "Loaded RMF graph at %.2f m spacing: %zu -> %zu nodes, %zu -> %zu edges, "
      "widest node spacing %.2f m (lane %zu)",
      static_cast<double>(target_node_spacing_), rmf.vertices.size(), graph.size(),
      rmf.lanes.size(), edges, static_cast<double>(widest), widest_lane);
    return true;
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(logger_, "Failed to load %s: %s", filepath.c_str(), ex.what());
    return false;
  }
}

}  // namespace nav2_route_rmf

PLUGINLIB_EXPORT_CLASS(nav2_route_rmf::NavGraphFileLoader, nav2_route::GraphFileLoader)
