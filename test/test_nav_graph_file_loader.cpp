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

#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_route_rmf/nav_graph_file_loader.hpp"
#include "nav2_route_rmf/lane_id.hpp"
#include "nav2_util/node_utils.hpp"

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

using namespace nav2_route;  // NOLINT
using nav2_route_rmf::NavGraphFileLoader;
using nav2_route_rmf::lane_id_key;
using nav2_route_rmf::laneOf;

namespace
{

std::string graph_path(const std::string & filename)
{
  return ament_index_cpp::get_package_share_directory("nav2_route_rmf") +
         "/test_graphs/" + filename;
}

/// A fresh route_server node with the requested loader spacing.
nav2_util::LifecycleNode::SharedPtr test_node(double interval)
{
  static int counter = 0;
  auto node = std::make_shared<nav2_util::LifecycleNode>(
    "loader_test_" + std::to_string(counter++));
  node->declare_parameter(
    "NavGraphFileLoader.target_node_spacing", rclcpp::ParameterValue(interval));
  return node;
}

struct LoadedGraph
{
  Graph graph;
  GraphToIDMap id_map;

  std::vector<const DirectionalEdge *> edges() const
  {
    std::vector<const DirectionalEdge *> out;
    for (const auto & node : graph) {
      for (const auto & edge : node.neighbors) {
        out.push_back(&edge);
      }
    }
    return out;
  }
};

/// Load a fixture graph at the given densification interval (<= 0 disables it).
LoadedGraph load(const std::string & filename, double interval)
{
  NavGraphFileLoader loader;
  loader.configure(test_node(interval));

  LoadedGraph loaded;
  EXPECT_TRUE(loader.loadGraphFromFile(loaded.graph, loaded.id_map, graph_path(filename)));
  return loaded;
}

float edge_length(const DirectionalEdge & edge)
{
  return std::hypot(
    edge.end->coords.x - edge.start->coords.x,
    edge.end->coords.y - edge.start->coords.y);
}

}  // namespace

TEST(NavGraphFileLoaderTest, no_edge_exceeds_the_densification_interval)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);
  ASSERT_FALSE(loaded.graph.empty());
  for (const auto * edge : loaded.edges()) {
    EXPECT_LE(edge_length(*edge), 5.0f + 1e-3f);
  }
}

TEST(NavGraphFileLoaderTest, disabled_interval_reproduces_the_file)
{
  const auto loaded = load("sparse.nav.yaml", 0.0);

  // 3 vertices, 3 lanes in the file, no synthesised nodes or edges.
  EXPECT_EQ(loaded.graph.size(), 3u);
  const auto edges = loaded.edges();
  EXPECT_EQ(edges.size(), 3u);

  // Edge ids are the file's lane indices.
  std::set<unsigned int> ids;
  for (const auto * edge : edges) {
    ids.insert(edge->edgeid);
  }
  EXPECT_EQ(ids, (std::set<unsigned int>{0u, 1u, 2u}));

  // A long lane is left long: nothing was inserted.
  bool has_long_edge = false;
  for (const auto * edge : edges) {
    has_long_edge |= edge_length(*edge) > 5.0f;
  }
  EXPECT_TRUE(has_long_edge);
}

TEST(NavGraphFileLoaderTest, closures_address_the_same_lanes_without_densification)
{
  // The lane key is stamped whether or not anything is split, so a closure
  // published in RMF lane indices reaches the same road at any interval. Here
  // the key also agrees with the edge id, which is what lets the stock
  // DynamicEdgesScorer stand in when nothing is densified.
  const auto loaded = load("sparse.nav.yaml", 0.0);

  for (const auto * edge : loaded.edges()) {
    unsigned int missing = 999u;
    EXPECT_NE(edge->metadata.getValue<unsigned int>(lane_id_key, missing), 999u)
      << "edge " << edge->edgeid << " has no " << lane_id_key;
    EXPECT_EQ(laneOf(edge), edge->edgeid);
  }
}

TEST(NavGraphFileLoaderTest, every_sub_edge_carries_its_originating_lane)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);

  // Lane 0 and lane 1 split into 4, lane 2 into 3.
  std::map<unsigned int, int> per_lane;
  for (const auto * edge : loaded.edges()) {
    unsigned int missing = 999u;
    EXPECT_NE(edge->metadata.getValue<unsigned int>(lane_id_key, missing), 999u)
      << "edge " << edge->edgeid << " has no " << lane_id_key;
    per_lane[laneOf(edge)]++;
  }

  EXPECT_EQ(per_lane[0u], 4);
  EXPECT_EQ(per_lane[1u], 4);
  EXPECT_EQ(per_lane[2u], 3);
}

TEST(NavGraphFileLoaderTest, edge_ids_are_unique_across_the_graph)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);
  const auto edges = loaded.edges();

  std::set<unsigned int> ids;
  for (const auto * edge : edges) {
    ids.insert(edge->edgeid);
  }
  EXPECT_EQ(ids.size(), edges.size());
}

TEST(NavGraphFileLoaderTest, file_node_ids_are_unchanged_by_densification)
{
  const auto sparse = load("sparse.nav.yaml", 0.0);
  const auto densified = load("sparse.nav.yaml", 5.0);

  ASSERT_GT(densified.graph.size(), sparse.graph.size());
  for (std::size_t i = 0; i < sparse.graph.size(); ++i) {
    EXPECT_EQ(densified.graph[i].nodeid, sparse.graph[i].nodeid);
    EXPECT_FLOAT_EQ(densified.graph[i].coords.x, sparse.graph[i].coords.x);
    EXPECT_FLOAT_EQ(densified.graph[i].coords.y, sparse.graph[i].coords.y);
  }

  // Synthesised nodes are addressable too.
  for (const auto & node : densified.graph) {
    EXPECT_EQ(densified.id_map.at(node.nodeid), node.nodeid);
  }
}

TEST(NavGraphFileLoaderTest, densified_sparse_graph_matches_the_dense_graph)
{
  const auto densified = load("sparse.nav.yaml", 5.0);
  const auto dense = load("dense.nav.yaml", 0.0);

  EXPECT_EQ(densified.graph.size(), dense.graph.size());
  EXPECT_EQ(densified.edges().size(), dense.edges().size());

  // Same geometry: every dense vertex is reproduced by densification.
  auto coords = [](const LoadedGraph & g) {
      std::multiset<std::pair<int, int>> out;
      for (const auto & node : g.graph) {
        out.emplace(
          static_cast<int>(std::lround(node.coords.x * 1000.0f)),
          static_cast<int>(std::lround(node.coords.y * 1000.0f)));
      }
      return out;
    };
  EXPECT_EQ(coords(densified), coords(dense));
}

TEST(NavGraphFileLoaderTest, a_two_way_lane_pair_shares_its_synthesised_nodes)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);

  // Lanes 0 and 1 are the two directions of one road. If each got its own
  // infill, a robot that localised onto one of them could not turn around
  // without driving to the far junction first.
  auto interior = [&loaded](unsigned int lane) {
      std::set<unsigned int> out;
      for (const auto * edge : loaded.edges()) {
        if (laneOf(edge) != lane) {
          continue;
        }
        for (const auto * node : {edge->start, edge->end}) {
          if (node->nodeid > 2u) {  // 0, 1, 2 come from the file.
            out.insert(node->nodeid);
          }
        }
      }
      return out;
    };

  EXPECT_EQ(interior(0u), interior(1u));
  EXPECT_EQ(interior(0u).size(), 3u);
}

TEST(NavGraphFileLoaderTest, lane_properties_survive_the_split)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);

  for (const auto * edge : loaded.edges()) {
    if (laneOf(edge) == 2u) {
      // Every property of the lane reaches every sub-edge as the file wrote it.
      float no_limit = -1.0f;
      EXPECT_FLOAT_EQ(edge->metadata.getValue<float>("speed_limit", no_limit), 2.5f);
      EXPECT_FLOAT_EQ(edge->edge_cost.cost, 6.0f);
      float no_cost = -1.0f;
      EXPECT_FLOAT_EQ(edge->metadata.getValue<float>("cost", no_cost), 6.0f);
    } else {
      // speed_limit 0.0 means "no constraint" in RMF and must not reach the scorer.
      EXPECT_EQ(edge->metadata.data.count("speed_limit"), 0u);
      EXPECT_FLOAT_EQ(edge->edge_cost.cost, 0.0f);
    }
  }
}

TEST(NavGraphFileLoaderTest, synthesised_nodes_lie_on_the_lane_they_split)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);

  // Lane 2 runs (20, 0) -> (20, 12); every node it introduced sits on x = 20.
  for (const auto * edge : loaded.edges()) {
    if (laneOf(edge) != 2u) {
      continue;
    }
    EXPECT_FLOAT_EQ(edge->start->coords.x, 20.0f);
    EXPECT_FLOAT_EQ(edge->end->coords.x, 20.0f);
  }
}

TEST(NavGraphFileLoaderTest, node_metadata_from_the_file_is_preserved)
{
  const auto loaded = load("sparse.nav.yaml", 5.0);

  std::string missing = "";
  EXPECT_EQ(loaded.graph[0].metadata.getValue<std::string>("name", missing), "start");
  bool not_charger = false;
  EXPECT_TRUE(loaded.graph[0].metadata.getValue<bool>("is_charger", not_charger));
  EXPECT_EQ(loaded.graph[1].metadata.getValue<std::string>("name", missing), "middle");
}

TEST(NavGraphFileLoaderTest, the_configured_frame_and_offsets_reach_every_node)
{
  auto node = test_node(5.0);
  node->declare_parameter(
    "NavGraphFileLoader.frame_id", rclcpp::ParameterValue(std::string("site")));
  node->declare_parameter("NavGraphFileLoader.origin_x", rclcpp::ParameterValue(100.0));
  node->declare_parameter("NavGraphFileLoader.origin_y", rclcpp::ParameterValue(-50.0));

  NavGraphFileLoader loader;
  loader.configure(node);

  Graph graph;
  GraphToIDMap id_map;
  ASSERT_TRUE(loader.loadGraphFromFile(graph, id_map, graph_path("sparse.nav.yaml")));

  for (const auto & graph_node : graph) {
    EXPECT_EQ(graph_node.coords.frame_id, "site");
  }
  // The first vertex is (0, 0) in the file.
  EXPECT_FLOAT_EQ(graph[0].coords.x, 100.0f);
  EXPECT_FLOAT_EQ(graph[0].coords.y, -50.0f);
}

TEST(NavGraphFileLoaderTest, parameters_are_scoped_by_the_configured_instance_name)
{
  // route_server names this loader in graph_file_loader before calling
  // configure(); an instance named anything else must still find its own
  // parameters rather than falling back to the class name's scope.
  auto node = std::make_shared<nav2_util::LifecycleNode>("scoped_instance_test");
  node->declare_parameter("graph_file_loader", rclcpp::ParameterValue(std::string("MyLoader")));
  node->declare_parameter("MyLoader.target_node_spacing", rclcpp::ParameterValue(5.0));
  node->declare_parameter(
    "MyLoader.frame_id", rclcpp::ParameterValue(std::string("odom")));

  NavGraphFileLoader loader;
  loader.configure(node);

  Graph graph;
  GraphToIDMap id_map;
  ASSERT_TRUE(loader.loadGraphFromFile(graph, id_map, graph_path("sparse.nav.yaml")));

  for (const auto & graph_node : graph) {
    EXPECT_EQ(graph_node.coords.frame_id, "odom");
  }
}

TEST(NavGraphFileLoaderTest, a_missing_file_is_reported_rather_than_thrown)
{
  NavGraphFileLoader loader;
  loader.configure(test_node(5.0));

  Graph graph;
  GraphToIDMap id_map;
  EXPECT_FALSE(loader.loadGraphFromFile(graph, id_map, graph_path("no_such_file.nav.yaml")));
  EXPECT_TRUE(graph.empty());
}

TEST(NavGraphFileLoaderTest, an_unknown_level_is_reported_rather_than_thrown)
{
  auto node = test_node(5.0);
  node->declare_parameter(
    "NavGraphFileLoader.level", rclcpp::ParameterValue(std::string("basement")));

  NavGraphFileLoader loader;
  loader.configure(node);

  Graph graph;
  GraphToIDMap id_map;
  EXPECT_FALSE(loader.loadGraphFromFile(graph, id_map, graph_path("sparse.nav.yaml")));
  EXPECT_TRUE(graph.empty());
}
