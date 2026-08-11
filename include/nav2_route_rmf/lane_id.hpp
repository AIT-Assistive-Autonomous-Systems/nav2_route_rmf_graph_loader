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

#ifndef NAV2_ROUTE_RMF__LANE_ID_HPP_
#define NAV2_ROUTE_RMF__LANE_ID_HPP_

#include <any>
#include <cmath>  // nav2_route/types.hpp calls hypotf without including it

#include "nav2_route/types.hpp"

/// The contract between this package's two plugins: the loader stamps the lane
/// an edge came from, the scorer closes on it. It lives in its own header
/// because neither plugin owns it, and because it is the whole public surface a
/// third scorer would need to join in.
namespace nav2_route_rmf
{

/// Metadata key naming the RMF lane a Nav2 edge was derived from. Every
/// sub-edge of one densified lane carries the same value; their edge ids differ.
constexpr const char * lane_id_key = "rmf_lane_id";

/**
 * @brief The RMF lane an edge came from, or its own id if it carries none.
 *
 * NavGraphFileLoader stamps the key whether or not it densifies, so
 * every edge it produces answers this. The fallback is for a graph that came
 * from some other loader, where the edge id is all there is.
 */
inline unsigned int laneOf(const nav2_route::DirectionalEdge * edge)
{
  const auto it = edge->metadata.data.find(lane_id_key);
  if (it == edge->metadata.data.end()) {
    return edge->edgeid;
  }

  // A graph file's scalars decode as int; this loader stamps unsigned int.
  if (const auto * lane = std::any_cast<unsigned int>(&it->second)) {
    return *lane;
  }
  if (const auto * lane = std::any_cast<int>(&it->second); lane && *lane >= 0) {
    return static_cast<unsigned int>(*lane);
  }
  return edge->edgeid;
}

}  // namespace nav2_route_rmf

#endif  // NAV2_ROUTE_RMF__LANE_ID_HPP_
