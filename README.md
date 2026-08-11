# nav2_route_rmf

Two [nav2_route](https://github.com/ros-navigation/navigation2/tree/main/nav2_route) plugins for RMF navigation graph files (`.nav.yaml`): a `GraphFileLoader` and an `EdgeCostFunction` for dynamic lane closures.

## Overview

`rmf_site_ros2` generates the `.nav.yaml` file during the build from the site description. A navigation graph can also be exported manually from `rmf_site_editor`.

`NavGraphFileLoader` reads that generated graph and converts it into the `nav2_route` graph representation used by `route_server`.

## Configuration

Configure `route_server` in your `nav2_params.yaml`:

```yaml
route_server:
  ros__parameters:
    graph_filepath: "/path/to/your/map.nav.yaml"
    graph_file_loader: "NavGraphFileLoader"
    NavGraphFileLoader:
      plugin: "nav2_route_rmf::NavGraphFileLoader"
      level: ""
      frame_id: "map"
      origin_x: 0.0
      origin_y: 0.0
      target_node_spacing: 0.0
```

### Parameters

| Parameter          | Type   | Default | Description |
|--------------------|--------|---------|-------------|
| `level`            | string | `""`    | Name of the RMF level to load. Must be set when the `.nav.yaml` contains more than one level; if left empty with multiple levels present, the loader will fail. |
| `frame_id`         | string | `"map"` | TF frame assigned to all graph node coordinates. |
| `origin_x`         | double | `0.0`   | X offset (metres) added to every vertex coordinate. Use when RMF and nav2 use different map origins. |
| `origin_y`         | double | `0.0`   | Y offset (metres) added to every vertex coordinate. |
| `target_node_spacing` | double | `0.0` | Desired spacing (metres) between graph nodes after densification. Actual spacing may be smaller because lanes are divided evenly. `0.0` or less loads the file's lanes unsplit, edge for edge. |

For a site graph already dense enough for Nav2, this is all the configuration required. The sections below explain optional densification and the accompanying lane-based scorer.

## Densification

The shared RMF and Nav2 graph is kept sparse because `rmf_traffic` planning cost grows with lane count. Nav2 has the opposite need: an edge is the unit `route_server` uses for starting, ending, blocking and rerouting, so one obstacle can make an entire long edge unusable. Setting `target_node_spacing` splits long lanes into evenly spaced intermediate nodes at load time without changing the shared file.

## Closing and repricing lanes

Densification turns one RMF lane into multiple Nav2 edges with different edge IDs. The stock `DynamicEdgesScorer` would therefore affect only one part of the lane.

`DynamicLanesScorer` instead closes or reprices every edge with the same `rmf_lane_id`.

Use it when densification is enabled and closure requests contain RMF lane IDs. A costmap keepout filter may block the same geometry, but it does not consume RMF lane closures. Deployments that do not publish RMF lane closures can omit this scorer.

```yaml
route_server:
  ros__parameters:
    edge_cost_functions: ["DistanceScorer", "CostmapScorer", "DynamicEdgesScorer"]
    DynamicEdgesScorer:
      plugin: "nav2_route_rmf::DynamicLanesScorer"
```

It takes no parameters and serves the same `nav2_msgs/srv/DynamicEdges` service as the stock `DynamicEdgesScorer` it replaces—keep the instance name `DynamicEdgesScorer` above to leave an existing closure client unchanged. IDs supplied through the service are interpreted as RMF lane IDs, not generated Nav2 edge IDs.
