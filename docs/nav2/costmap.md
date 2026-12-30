English · [한국어](costmap_KO.md)

# costmap — CostmapNode, layers, and filters

> **Summary**: Layers the map (`map`), laser (`scan`), point clouds (`voxel_layer`), and map marker zones (`map_markers`) in turn to build a grid with a **0~255 cost per cell**, and publishes it on `<name>/costmap`. planner_server and controller_server read this node's `costmap()` directly.

## When to use

- When using nav2 you **always create two**.
  - `global_costmap` — `map` frame, full map size, for path planning.
  - `local_costmap` — `odom` frame, a small window that follows the robot (rolling window), obstacles seen by the laser, for path following.
- When you want **no-go zones** (keepout) or **slow zones** (speed) on the map to affect driving.

## Cost values

| Value | Name | Meaning | When published as `OccupancyGrid` |
|---|---|---|---|
| 0 | `FREE_SPACE` | Free | 0 |
| 1~252 | (inflation cost) | Smaller the farther from a wall | `1 + 97·(c−1)/251` |
| 253 | `INSCRIBED_INFLATED_OBSTACLE` | If the robot center is here, the body touches a wall | 99 |
| 254 | `LETHAL_OBSTACLE` | Wall or obstacle | 100 |
| 255 | `NO_INFORMATION` | Unknown | −1 |

Planners and controllers treat **253 and above as blocked**.

## Flow diagram

A single `rebuild()` paints the layers in this order (only those listed in `plugins`).

```mermaid
flowchart TD
  subgraph BASE["1. Base"]
    direction LR
    G1["global (rolling_window=false)<br/>static_layer: copies the map as is<br/>map size · resolution · origin"]
    G2["local (rolling_window=true)<br/>width×height window centered on the robot<br/>if static_layer is present and the map frame matches, copies the window area from the map"]
  end
  BASE --> OB["2. obstacle_layer<br/>obstacle cells remembered from the laser = 254"]
  OB --> VX["3. voxel_layer<br/>cloud points in the height band = 254<br/>(2D grid + optional height layers)"]
  VX --> DN["4. denoise_layer<br/>small groups of 254 cells = 0"]
  DN --> KO["5. keepout_filter<br/>cells inside kind 'keepout' zones = 254"]
  KO --> IN["6. inflation_layer<br/>spread cost around 254 cells"]
  IN --> PUB["swap costmap_ → publish 'node_name/costmap' (latched)"]
  SP["speed_filter (separate, periodic)<br/>if the robot is inside a kind 'speed' zone<br/>publish speed_limit"]
```

When it repaints:

```mermaid
flowchart LR
  M["map received"] --> R["rebuild()"]
  K["map_markers received<br/>(with keepout_filter)"] --> R
  T["timer 1/update_frequency<br/>(with rolling_window, obstacle_layer or voxel_layer)"] --> R
  S["scan received"] --> O["update only the obstacle cell set<br/>(painted on the next rebuild)"]
```

## How it works

### static_layer

Converts `map` (OccupancyGrid) cell by cell: **65 or above → 254**, 0~64 → 0, −1 (unknown) → 255 if `track_unknown_space`, otherwise 0. No intermediate costs are produced. When an empty map (size 0) arrives, the global costmap is cleared and an empty grid is published.

### obstacle_layer

- Subscribes to `<source>.topic` for each source in `observation_sources`.
- When a scan arrives, from the sensor position (TF at the scan time → latest on failure) along each beam:
  - cells the beam passed through are **cleared** (up to `raytrace_max_range`, or `range_max` if the beam hit nothing).
  - if the hit point is within `obstacle_max_range`, that cell is **remembered as an obstacle**.
- The memory is a set of grid coordinates relative to (0, 0) in `global_frame`, so it persists as the rolling window moves. It does not fade over time; cells are cleared **only when a beam passes through them**.
- With `scan_period > 0`, scans arriving more often than that are dropped.
- On a rolling costmap, remembered cells that have left the window are forgotten.

### voxel_layer

Point cloud obstacles, for robots with altitude (drones) or 3D sensors. Add `voxel_layer` to `plugins`.

- Subscribes to `<source>.topic` (`PointCloud2`, `QOS_SENSOR_DATA`) for each source in `point_cloud_sources` (default `map_surface`; a lidar `points` topic works too).
- A cloud in another frame is moved into `global_frame` with the TF at its stamp (latest TF if that fails; dropped if there is none).
- **Each message is the whole current obstacle set of that source**: the previous points are discarded. There is no ray clearing and no expiry.
- Points with `min_obstacle_height ≤ z ≤ max_obstacle_height` (z in `global_frame`) become 254 in the 2D grid. With `z_voxels > 0` points, also those above `max_obstacle_height`, are marked in their height layer: layer `k` covers `[origin_z + k·z_resolution, origin_z + (k+1)·z_resolution)`.
- The 2D map (`static_layer`) has no height, so only its **unknown** cells are copied to the height layers. Map walls are not in them; walls must come from the clouds. `keepout_filter` applies to all layers.
- `z_voxels = 0` keeps a pure 2D costmap (the cloud is only projected).
- `cloud_min_range` (default 0.0 m) drops points closer to the sensor than that — the robot's own gripper in front of a wrist camera, inside the camera's minimum range. It applies only to clouds still in the sensor frame.
- Inflation runs per layer; cells within the inscribed radius above or below a wall become 253.
- With height layers, controllers and behaviors check collision at the robot's altitude (a height outside the layers counts as blocked), and Navfn, Theta\* and Smac 2D can plan in 3D ([planners.md](planners.md#3d-planning)).
- It also publishes `<node_name>/costmap_voxels` (`PointCloud2`, latched): one coloured point per costed voxel. Only the outer voxels of obstacles are sent, byte 16 of each point is the kind (1–253 cost, 254 obstacle, 255 obstacle with open top), and above 120 000 points the inflation tail is dropped, then points are subsampled.

### footprint clearing

`obstacle_layer.footprint_clearing_enabled` · `voxel_layer.footprint_clearing_enabled` (default `true`, as in Nav2): cells under the robot footprint (outline and inside; without a `footprint`, a circle of `robot_radius`) are not obstacles of that sensor layer — a camera that sees the robot's own arm does not block the robot. Map walls (`static_layer`) and keepout zones under the robot stay. Such a cell is also dropped from the obstacle memory. Only the 2D grid is cleared, not the height layers. An arm that reaches past the footprint still marks obstacles.

### denoise_layer

Nav2's `DenoiseLayer`: groups of connected 254 cells with **fewer than** `denoise_layer.minimal_group_size` cells (default 2: lone cells) become 0. `denoise_layer.group_connectivity_type` 8 (default) also joins cells that touch at a corner, 4 only at a side. It runs after the sensor layers and before keepout and inflation, on the 2D grid only (not the height layers). Small groups of the map are removed too when `static_layer` is in the same costmap. Compare the size of the real obstacles in cells before raising the value: a small object seen only in part can be 2 to 4 cells of 5 cm.

### keepout_filter

For each zone in `map_markers` with `kind == "keepout"`, it transforms the ground-projected polygon (polygons as is, boxes by their four corners, spheres approximated as circles) into the costmap frame (TF) and paints **cells whose center is inside the polygon as 254**. It paints **before** inflation, so inflation cost also forms around the zone.

### inflation_layer

Stamps a circular kernel (inscribed radius = `robot_radius`, or the nearest footprint edge) only from **edge** 254 cells (those with a non-254 cell above, below, left, or right). For distance `d`:

- `d ≤ robot_radius` → 253 (inscribed radius = body touches)
- `robot_radius < d ≤ inflation_radius` → `252 · exp(−cost_scaling_factor · (d − robot_radius))`

Existing larger values are left alone. Unknown cells (255) are overwritten only by values of 253 or more.

```mermaid
flowchart LR
  W["wall (254)"] --- A["d ≤ robot_radius<br/>253"] --- B["exponential decay<br/>252·e^(−k(d−r))"] --- C["d > inflation_radius<br/>original value"]
```

### speed_filter

Every `update_frequency` period it checks the robot pose (`global_frame → robot_base_frame`) and publishes on the `speed_limit` topic (latched) the **smallest** `properties.speed_limit` (m/s) among the `kind == "speed"` zones containing the robot. Outside all zones it publishes 0 (= no limit). It publishes **only when the value changes**. controller_server follows this value.

### footprint

`footprint` is a polygon string `"[[x, y], ...]"` in `robot_base_frame`; empty or `"[]"` (default) means a circle of `robot_radius`. With a footprint, inflation uses its inscribed radius (nearest edge), controllers, Rotation Shim and behaviors check the polygon outline at each pose against 254, and planners still check only the center cell.

## Interface

### Topics

| Direction | Name (parameter) | Type | QoS | When |
|---|---|---|---|---|
| In | `map` (`map_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | `static_layer` |
| In | `<source>.topic` (default `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | `obstacle_layer` |
| In | `<source>.topic` (default `map_surface`) | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | `voxel_layer` |
| In | `map_markers` (`markers_topic`) | `srf_msgs/MapMarkers` | `QOS_LATCHED` | `keepout_filter` or `speed_filter` |
| In | `tf`, `tf_static` | | | always |
| Out | `<node_name>/costmap` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | every rebuild |
| Out | `<node_name>/costmap_voxels` | `sensor_msgs/PointCloud2` | `QOS_LATCHED` | every rebuild with height layers |
| Out | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | `speed_filter`, when the value changes |

Parameter `enable_costmap` (and `enable_costmap_voxels`): `false` publishes one empty grid (cloud) and stops publishing (the costmap is still computed and used); `true` publishes again. `enable_speed_limit=false` only stops publishing: the last speed limit stays in force.

### Services

| Name | Type | What it does |
|---|---|---|
| `<node_name>/clear_entirely_<node_name>` | `std_srvs/Trigger` | Forgets every obstacle the sensors marked and repaints. The map and the zones stay. The next scan marks again what is there. Call it after the robot was given a new pose (`initialpose`): what it marked at the wrong place is out of reach of its laser and would stay |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `global_frame` | string | `"map"` | | Costmap frame (`odom` for local) |
| `robot_base_frame` | string | `"base_footprint"` | | |
| `plugins` | string[] | `["static_layer", "inflation_layer"]` | Only `static_layer` · `obstacle_layer` · `voxel_layer` · `denoise_layer` · `inflation_layer` · `keepout_filter` · `speed_filter` | Layers and filters to enable (paint order is fixed as in the diagram above) (read-only) |
| `robot_radius` | double | `0.1` | > 0 | Robot radius = inscribed radius (m) |
| `footprint` | string | `"[]"` | `[]` or a polygon | See [footprint](#footprint) |
| `inflation_radius` | double | `0.55` | > 0 | Inflation end distance (m) |
| `cost_scaling_factor` | double | `3.0` | > 0 | Inflation decay rate |
| `track_unknown_space` | bool | `true` | | Whether map −1 becomes 255 (unknown) or 0 (free) |
| `map_topic` | string | `"map"` | | Read-only |
| `rolling_window` | bool | `false` | | Window that follows the robot (read-only) |
| `width` · `height` | double | `3.0` · `3.0` | > 0 | Window size (m, when rolling) |
| `resolution` | double | `0.05` | > 0 | Cell size (m, when rolling; global uses the map resolution) |
| `update_frequency` | double | `5.0` | > 0 | Rebuild and speed_filter rate (Hz; a change through `set_parameters` rebuilds the timers) |
| `scan_period` | double | `0.0` | ≥ 0 | Minimum scan interval (s); 0 = use all |
| `observation_sources` | string[] | `["scan"]` | | obstacle_layer source names (read-only) |
| `<source>.topic` | string | source name | | (declared only with obstacle_layer) (read-only) |
| `obstacle_max_range` | double | `2.5` | > 0 | Points farther than this are not added as obstacles (m) |
| `raytrace_max_range` | double | `3.0` | > 0 | Max length of clearing beams (m) |
| `markers_topic` | string | `"map_markers"` | | Read-only |
| `speed_limit_topic` | string | `"speed_limit"` | | |

Declared only with `voxel_layer` (the height values repaint at once when changed):

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `point_cloud_sources` | string[] | `["map_surface"]` | | Source names (read-only) |
| `<source>.topic` | string | source name | | Read-only |
| `min_obstacle_height` | double | `0.05` | | Lower points are ignored (floor), m |
| `max_obstacle_height` | double | `2.0` | | Higher points are left out of the 2D grid, m. The height layers (`z_voxels`) still get them |
| `z_voxels` | int | `16` | 0–1024 | Number of height layers, 0 = 2D only |
| `z_resolution` | double | `0.2` | > 0 | Layer thickness, m |
| `origin_z` | double | `0.0` | | Bottom of layer 0, m |
| `cloud_min_range` | double | `0.0` | ≥ 0 | Points closer to the sensor than this are dropped (m); for clouds in the sensor frame |

Declared only with the layer in `plugins` (repaint at once when changed):

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `obstacle_layer.footprint_clearing_enabled` · `voxel_layer.footprint_clearing_enabled` | bool | `true` | | See [footprint clearing](#footprint-clearing) |
| `denoise_layer.minimal_group_size` | int | `2` | 1–1000000 | Smaller groups are removed; 1 removes nothing |
| `denoise_layer.group_connectivity_type` | int | `8` | 4 or 8 | Neighbors that make a group |

### C++ accessors

| Function | Returns |
|---|---|
| `costmap()` | `std::shared_ptr<const Costmap>` — the last completed grid (`nullptr` if none). It is replaced wholesale, so a pointer you hold is safe to read |
| `get_robot_pose()` | `std::optional<Pose2D>` — robot x, y, yaw in `global_frame` |
| `get_robot_z()` | `std::optional<double>` — robot height in `global_frame` |
| `get_robot_footprint()` | `std::vector<Point>` — the `footprint` polygon, empty without one |
| `get_inscribed_radius()` · `get_circumscribed_radius()` | Distance to the nearest edge · farthest corner of the `footprint` (m); both are `robot_radius` without one |
| `global_frame()` · `robot_base_frame()` · `buffer()` | Frame names and TF buffer |

## Example

```cpp
#include "srf_nav/nodes/costmap_node.hpp"

// Global: map + keepout zones + inflation + speed zones
auto global = std::make_unique<srf_nav::CostmapNode>(
    context, "global_costmap",
    std::map<std::string, srf_engine::ParamValue>{
        {"global_frame", std::string("map")},
        {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
        {"robot_radius", 0.22},
        {"inflation_radius", 0.55},
        {"cost_scaling_factor", 3.0}});

// Local: laser obstacles + keepout zones + inflation, 3×3 m around the robot
auto local = std::make_unique<srf_nav::CostmapNode>(
    context, "local_costmap",
    std::map<std::string, srf_engine::ParamValue>{
        {"global_frame", std::string("odom")},
        {"plugins", std::vector<std::string>{"obstacle_layer", "keepout_filter", "inflation_layer"}},
        {"rolling_window", true}, {"width", 3.0}, {"height", 3.0}, {"resolution", 0.05},
        {"update_frequency", 10.0},
        {"observation_sources", std::vector<std::string>{"scan"}},
        {"scan.topic", std::string("scan")},
        {"robot_radius", 0.22}, {"inflation_radius", 0.35}});
```

Zones come in through `map_markers`, published by the `map_marker` node. For example: one kind `keepout` polygon, and one kind `speed` polygon with `properties: speed_limit=0.15` ([Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)).

## Compared with ROS 2 Nav2

- **Same**: cost values (0/253/254/255) and the `OccupancyGrid` conversion rule, the inflation formula, layer names, the `<name>/costmap` topic, and the `SpeedLimit` convention.
- **Different**:
  - Layers are not plugins but **a fixed set of seven, enabled by name**, and the paint order is fixed too.
  - **Costmap filters are built from map marker zones, not mask images** (`keepout_filter`, `speed_filter`). There is no `filter_info` server or mask topic.
  - Planners ignore the `footprint` polygon (center cell only).
  - Obstacle memory has no time decay. `voxel_layer` takes each cloud as the whole obstacle set: no raytracing or voxel clearing.
  - static_layer has no intermediate costs (`unknown_cost_value`, `lethal_cost_threshold` parameters). The threshold 65 is a code constant.
  - No lifecycle. `clear_entirely_<name>` answers a `Trigger` instead of `nav2_msgs/ClearEntireCostmap`, and there are no `clear_around_*` and `clear_except_*` services.

## Caveats and limitations

- Using `obstacle_layer` on a non-rolling costmap requires **a map (static_layer)** to provide the base.
- Obstacle memory keeps accumulating unless cleared. Obstacles where beams can't reach (e.g. behind the laser) remain.
- Changing a shape or inflation value (`robot_radius`, `footprint`, `inflation_radius`, `cost_scaling_factor`, `track_unknown_space`, `resolution`, `width`, `height`) through `set_parameters` rebuilds the costmap at once, even on a static-only costmap. Changing `resolution` drops the remembered obstacles (the next scan marks them again).
- Even with static_layer on a rolling costmap, the map is copied **only when the map frame matches the costmap frame** (a `map` map is not put into an `odom` costmap).
- If a keepout zone is in another frame whose TF isn't available yet, that zone is skipped (it gets painted on a rebuild after the TF appears — the global costmap only rebuilds when the map or markers change, so this can be late).
- If `speed_filter` is enabled on both the global and local costmaps, both publish on the same `speed_limit` topic. Enable it on only one.

## Related docs

- [nav2 overview](README.md) · [planner_server](planner_server.md) · [controller_server](controller_server.md)
- [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md) (creating zones) · [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md)

## Source locations

- [`include/srf_nav/nodes/costmap_node.hpp`](../../include/srf_nav/nodes/costmap_node.hpp) · [`costmap_node.cpp`](../../src/nodes/costmap_node.cpp)
- [`include/srf_nav/costmap/costmap.hpp`](../../include/srf_nav/costmap/costmap.hpp) · [`costmap.cpp`](../../src/costmap/costmap.cpp) — grid, inflation, conversion tables
- [`tests/test_costmap_filters.cpp`](../../tests/test_costmap_filters.cpp) — keepout and speed filter tests · [`tests/test_nav_3d.cpp`](../../tests/test_nav_3d.cpp) — voxel layer and 3D driving
