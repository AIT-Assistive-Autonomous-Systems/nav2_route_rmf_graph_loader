# nav2_route_rmf_graph_loader

A [nav2_route](https://github.com/ros-navigation/navigation2/tree/main/nav2_route) `GraphFileLoader` plugin that parses RMF navigation graph files (`.nav.yaml`).

## Overview

`rmf_site_ros2` generates the `.nav.yaml` file during the build from the site description. A navigation graph can also be exported manually from `rmf_site_editor`.

This loader reads that generated graph and converts it into the `nav2_route` graph representation used by `route_server`.

## Configuration

Configure `route_server` in your `nav2_params.yaml`:

```yaml
route_server:
  ros__parameters:
    graph_filepath: "/path/to/your/map.nav.yaml"
    graph_file_loader: "RmfNavYamlGraphFileLoader"
    RmfNavYamlGraphFileLoader:
      plugin: "nav2_route::RmfNavYamlGraphFileLoader"
      level: ""
      frame_id: "map"
      origin_x: 0.0
      origin_y: 0.0
```

### Parameters

| Parameter  | Type   | Default | Description |
|------------|--------|---------|-------------|
| `level`    | string | `""`    | Name of the RMF level to load. Must be set when the `.nav.yaml` contains more than one level; if left empty with multiple levels present, the loader will fail. |
| `frame_id` | string | `"map"` | TF frame assigned to all graph node coordinates. |
| `origin_x` | double | `0.0`   | X offset (metres) added to every vertex coordinate. Use when RMF and nav2 use different map origins. |
| `origin_y` | double | `0.0`   | Y offset (metres) added to every vertex coordinate. |

