English · [한국어](README_KO.md)

# srf-nav

**Tell it where. It finds the way.** A Nav2-style navigation stack in plain C++, with the names you know from ROS 2. [See it on the site](https://dooboostore-robotics.github.io/package/srf-nav).

![A map of a room in the web viewer: the robot, its planned path to the goal, a no-go zone and a slow zone](docs/images/front/hero.jpg)

*The planned path (orange) goes from the robot to the goal, through a slow zone and past a no-go zone. Simulation.*

| Go to a goal | Know where not to go | Drive or fly |
|---|---|---|
| Send `navigate_to_pose`. It plans, follows and replans; when stuck it turns, backs up or waits and tries again. | Walls and what the lidar sees get a safety margin. Draw no-go and slow zones on the map, and the robot keeps to them. | The same planners and controllers work with height, for drones (tried in simulation). For wheeled robots nothing changes. |

## Try it: a path around a wall

Three meters square, one wall, one question: how do I get to the other side? The answer, as points in meters, goes up to the gap above the wall and down again:

```text
0.53 0.53
0.68 1.33
0.88 2.12
1.68 2.58
2.12 1.83
2.12 1.03
```

```cpp
#include <cstdio>
#include <thread>
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

int main() {
  srf_engine::Context context;
  srf_engine::msgs::OccupancyGrid map;  // 3 x 3 m in cells of 0.05 m
  map.info.width = map.info.height = 60;
  map.data.assign(60 * 60, 0);
  for (int y = 0; y < 40; ++y) map.data[y * 60 + 30] = 100;  // wall, open above 2 m

  srf_engine::Node(context, "map_source").publish("map", map, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode costmap(context, "global_costmap", {{"robot_radius", 0.1}});
  srf_nav::PlannerServerNode planner(context, costmap);
  while (!costmap.costmap()) std::this_thread::sleep_for(std::chrono::milliseconds(10));

  srf_nav::ComputePathToPoseGoal goal;
  goal.use_start = true;
  goal.start.pose.position = {0.5, 0.5, 0.0};
  goal.goal.pose.position = {2.5, 0.5, 0.0};
  const auto path = planner.compute_path(goal).path.poses;
  for (std::size_t i = 0; i < path.size(); i += 16)
    std::printf("%.2f %.2f\n", path[i].pose.position.x, path[i].pose.position.y);
}
```

No robot and no configuration file. Build it with the `CMakeLists.txt` of [Use it in your project](#7-use-it-in-your-project). To drive a robot, add the controller and the navigator: [full example](docs/nav2/README.md#example-full-stack).

## What is inside

Navigation for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a **Nav2-style stack** (costmaps, global planners, local controllers, recovery behaviors and a behavior-tree navigator), the standalone **driving nodes** that sit around it (a lightweight A\* navigator, a velocity smoother and a collision monitor), **frontier exploration**, the nav2 **messages** with their wire codecs, and **viewer panels** for srf-viz.

The map nodes live in [srf-map](https://github.com/dooboostore-robotics/srf-map). It uses the same action names, messages and plugin names as ROS 2 Nav2. Everything is in the `srf_nav` namespace under `srf_nav/` — the path is the library is the namespace; class, message, action and service names stay Nav2's on purpose.

## Nodes

| Node (class) | Default name | What it does | Doc |
|---|---|---|---|
| `srf_nav::BtNavigatorNode` | `bt_navigator` | Takes `navigate_to_pose` / `navigate_through_poses` and runs plan → follow → recover → replan | [bt_navigator.md](docs/nav2/bt_navigator.md) |
| `srf_nav::PlannerServerNode` | `planner_server` | `compute_path_to_pose` / `compute_path_through_poses`: a path on the global costmap (Navfn, Theta\*, Smac 2D, Smac Hybrid) | [planner_server.md](docs/nav2/planner_server.md) · [planners.md](docs/nav2/planners.md) |
| `srf_nav::ControllerServerNode` | `controller_server` | `follow_path`: velocity every cycle from the local costmap (Regulated Pure Pursuit, DWB, MPPI, Rotation Shim) | [controller_server.md](docs/nav2/controller_server.md) · [controllers.md](docs/nav2/controllers.md) |
| `srf_nav::BehaviorServerNode` | `behavior_server` | `spin` · `backup` · `wait` recovery behaviors | [behavior_server.md](docs/nav2/behavior_server.md) |
| `srf_nav::CostmapNode` | (given) | Layers the map, lidar and map-marker zones (keepout, speed) into a per-cell cost; global and local instances | [costmap.md](docs/nav2/costmap.md) |
| `srf_nav::NavigatorNode` | `navigator` | Lightweight navigation in one node: A\* on `map` to `goal_pose` / `goal_poses`, then path following | [navigator.md](docs/navigator.md) |
| `srf_nav::VelocitySmootherNode` | `velocity_smoother` | Limits velocity commands to max speed and acceleration; ramps to zero when input stops | [velocity_smoother.md](docs/velocity_smoother.md) |
| `srf_nav::CollisionMonitorNode` | `collision_monitor` | Last safety stage: stops, slows or limits the command when lidar points enter zones around the robot (shapes can depend on the velocity) | [collision_monitor.md](docs/collision_monitor.md) |
| `srf_nav::FrontierExplorerNode` | `explore` | `explore` action: sends `navigate_to_pose` goals to frontiers until the map is complete | [frontier_explorer.md](docs/frontier_explorer.md) |

Planners and controllers are plugins (`NavPlannerPlugin`, `NavControllerPlugin`) registered by name; you can add your own ([planners.md › Writing your own](docs/nav2/planners.md#writing-your-own), [controllers.md](docs/nav2/controllers.md)).

## Flow

```mermaid
flowchart LR
  G["app · viewer"] -- "navigate_to_pose" --> BT["bt_navigator"]
  BT --> PS["planner_server<br/>global costmap"]
  BT --> CS["controller_server<br/>local costmap"]
  BT -- "when stuck" --> BS["behavior_server<br/>spin · backup<br/>wait"]
  CS & BS -- "cmd_vel_nav" --> V["twist_mux<br/>velocity_smoother"]
  V --> C["collision_monitor<br/>lidar"]
  C -- "cmd_vel" --> W["wheels"]
```

Parts, threads, failure and cancel: [architecture](docs/architecture.md). Every message field and error code: [messages](docs/messages.md).

## Actions, services and topics

All names are global (no node-name prefix; one nav2 stack per `Context`).

| Name | Kind | Node | Message |
|---|---|---|---|
| `navigate_to_pose` · `navigate_through_poses` | action | bt_navigator | `nav2_msgs/NavigateToPose` · `NavigateThroughPoses` |
| `compute_path_to_pose` · `compute_path_through_poses` | action | planner_server | `nav2_msgs/ComputePathToPose` · `ComputePathThroughPoses` |
| `follow_path` | action | controller_server | `nav2_msgs/FollowPath` |
| `spin` · `backup` · `wait` | action | behavior_server | `nav2_msgs/Spin` · `BackUp` · `Wait` |
| `is_path_valid` | service (in-process) | planner_server | `nav2_msgs/IsPathValid` |
| `planner_server/list_plugins` · `controller_server/list_plugins` | service | the node of that name | `std_msgs/String` → JSON in `std_msgs/String` |
| `plan` | topic (latched) | planner_server, bt_navigator, navigator | `nav_msgs/Path` |
| `local_plan` | topic | controller_server | `nav_msgs/Path` |
| `<costmap_name>/costmap` | topic (latched) | CostmapNode, navigator (`global_costmap/costmap`, `local_costmap/costmap`) | `nav_msgs/OccupancyGrid` |
| `<costmap_name>/costmap_voxels` | topic (latched) | CostmapNode (`voxel_layer`) | `sensor_msgs/PointCloud2` |
| `<node>/set_parameters` `enable_<topic>` | parameter | every node | bool: publish that topic (`enable_cmd_vel`, `enable_costmap`, `enable_plan`, …) |
| `speed_limit` | topic (latched) | CostmapNode (`speed_filter`) → controller_server | `nav2_msgs/SpeedLimit` |
| `goal_status` | topic (latched) | bt_navigator, navigator | `std_msgs/String` |
| `goal_pose` · `goal_poses` → `cmd_vel_nav` | topics | navigator | `geometry_msgs/PoseStamped` · `nav_msgs/Path` → `geometry_msgs/Twist` |
| `cmd_vel_mux` → `cmd_vel_smoothed` | topics | velocity_smoother | `geometry_msgs/Twist` |
| `cmd_vel_mux` + `scan` → `cmd_vel`, `collision_status` | topics | collision_monitor | `geometry_msgs/Twist`, `sensor_msgs/LaserScan` → `geometry_msgs/Twist`, `std_msgs/String` |
| `explore` | action | frontier_explorer | `std_msgs/String` goal / result |

### 3D driving (robots with altitude)

All opt-in except footprint clearing; with the other defaults ground robots behave as before.

- **Costmap**: add `voxel_layer` to `plugins`. Points of the `PointCloud2` sources (`point_cloud_sources`, default `map_surface`) between `min_obstacle_height` and `max_obstacle_height` (0.05–2.0 m) become obstacles and are also marked in height layers `z_voxels` · `z_resolution` · `origin_z` (16 · 0.2 · 0.0). One message is the whole obstacle set of its source (no ray clearing). `cloud_min_range` (0.0 m) drops points closer than that to the sensor (the robot's own gripper in a wrist camera) — for clouds in the sensor frame. 2D map walls are not in the height layers.
- **Costmap noise**: cells under the robot footprint are cleared from `obstacle_layer` and `voxel_layer` (`<layer>.footprint_clearing_enabled`, default `true`). `denoise_layer` in `plugins` removes groups of fewer than `denoise_layer.minimal_group_size` (2) obstacle cells. Both work as in Nav2.
- **Planner**: with height layers Navfn · Theta\* · Smac 2D search in 3D; otherwise the 2D path gets a start→goal altitude ramp. `plan_3d` (default `true`; `false` for wheeled robots), `keep_altitude` (default `false`; a goal z of 0 means "keep the current height").
- **Controller**: `max_vel_z` > 0 follows the path height with `linear.z` (`altitude_gain` 1.0, `altitude_lookahead_dist` 0.5, `general_goal_checker.z_goal_tolerance` 0.15); a larger height error is corrected before moving forward. Sideways `linear.y`: DWB `max_vel_y`, MPPI `motion_model: Omni`.
- **velocity_smoother · collision_monitor**: pass `linear.y` / `linear.z` (`max_linear_speed_y|z`, `max_linear_accel_y|z`).
- **Limits**: recovery behaviors move on the ground only. `navigate_through_poses` and `compute_path_through_poses` do not keep the height for 2D waypoints (z = 0).

Full parameters: [docs/nav2](docs/nav2/README.md).

### Across processes: the wire codecs

`srf_nav::register_codecs()` (`srf_nav/codecs.hpp`) registers the codecs of the four navigate / compute-path actions and, through `srf_map::register_codecs()`, the map services (load, save, delete, map files) with srf-engine's peer network (`net::register_action_codec`, `net::register_rpc_codec`). `tests/test_nav_codecs.cpp` pins the bytes. Apps that talk to each other must be built from the same srf version (the peer protocol version is checked when they connect). `follow_path`, `spin`, `backup`, `wait` and `is_path_valid` have no codec: they stay inside one `Context`. It is idempotent; `BtNavigatorNode`, `PlannerServerNode`, `FrontierExplorerNode` and the viewer plugins call it themselves. Call it yourself in a process that only sends these goals or calls to another process.

A typical velocity chain: nav2 / navigator → `cmd_vel_nav` → `twist_mux` ([srf-mux](https://github.com/dooboostore-robotics/srf-mux)) → `velocity_smoother` → `collision_monitor` → `cmd_vel` → wheel controller. See [docs/nav2/README.md](docs/nav2/README.md) for the full data flow.

## Getting started

Copy the blocks in order. They were run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines on 2026-12-15, before srf-tf and srf-map became dependencies.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib, zstd and libsodium (for srf-engine) — nothing else.

CMake also pulls in [srf-tf](https://github.com/dooboostore-robotics/srf-tf) and [srf-map](https://github.com/dooboostore-robotics/srf-map) the same way (sibling checkout, else downloaded; `SRF_TF_DIR`, `SRF_MAP_DIR`).

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/srf-nav.git && cd srf-nav
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The library needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine). If a checkout sits next to this repo (`../srf-engine`, or `-DSRF_ENGINE_DIR=/path`) it is used; otherwise the first configure downloads it from GitHub (`-DSRF_ENGINE_GIT_TAG=main`), so it needs network access. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

`SRF_NAV_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_nav_tests`: the whole Nav2-style stack driving to goals, every planner and controller plugin, costmap filters, the wire codecs, frontier exploration, parameters and 3D driving). The concurrency stress test runs only with `SRF_STRESS=1`.

### 6. Try it

```bash
./build/srf_nav2_bench
```

It builds a 10 × 10 m map with walls and times each global planner and local controller on it, one line each, such as `Navfn (A*)  32.157 ms/op`. Measured on 2026-12-24 on a laptop (Intel(R) Core(TM) Ultra 9 275HX) that was busy with other work (load average 18–33), 5 runs, median (lowest–highest): Navfn 32.2 ms (20.3–41.7), MPPI 0.310 ms (0.166–0.330). One run took 15–21 s. A full robot driving with this stack is in the [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator#getting-started) and [srf-examples](https://github.com/dooboostore-robotics/srf-examples#getting-started).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine, srf-tf and srf-map come along unless your project already has their targets):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_nav GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-nav.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_nav)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), engine first, srf-nav last:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-tf.git libs/srf-tf
git submodule add https://github.com/dooboostore-robotics/srf-map.git libs/srf-map
git submodule add https://github.com/dooboostore-robotics/srf-nav.git libs/srf-nav
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-tf)
add_subdirectory(libs/srf-map)
add_subdirectory(libs/srf-nav)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. Example code is in the next section.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The first configure hangs or fails at `srf_engine`** — it is cloning srf-engine from GitHub. Check the network/proxy, or clone it yourself next to this repo (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) and configure again.
- **Strange errors after switching compilers or CMake versions** — configure into a new build directory or delete `build/`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## Use it in your srf project

Add the library to your build as in [Getting started › 7](#7-use-it-in-your-project), then create the nodes:

```cpp
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}}});
srf_nav::CostmapNode local(context, "local_costmap", {{"global_frame", "odom"}, {"rolling_window", true},
                                                    {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}}});
srf_nav::PlannerServerNode planner(context, global);       // costmaps are borrowed: create them first, keep them alive longer
srf_nav::ControllerServerNode controller(context, local);
srf_nav::BtNavigatorNode navigator(context);               // now send a navigate_to_pose goal
```

A complete example (parameters, behaviors, sending a goal) is in [docs/nav2/README.md › Example](docs/nav2/README.md#example-full-stack).

## Viewer plugins

Panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers, under `viz/`:

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin ids |
|---|---|---|---|
| Qt | `srf_nav::viz_qt` (`viz/qt/srf_nav_qt_plugins.hpp`) | `srf_nav::viz::register_qt_plugins(registry, options.plugins);` | `slam` (dock "SLAM / Map"), `navigation` (dock "Navigation"), `mapeditor` (tab "Map editor") |
| Terminal | `srf_nav::viz_tui` (`viz/tui/slam_plugin.hpp` · `navigation_plugin.hpp`; models in `viz/core` = `srf_nav::viz_core`) | `registry.add("slam", [] { return std::make_unique<srf_nav::viz::SlamTuiPlugin>(); });` (and `NavigationTuiPlugin`) | `slam` (SLAM on/off · save · hole filling · load · unload · delete · status), `navigation` (initial pose, goal and waypoints picked on the map · preview · go · cancel · progress) |
| Web | `srf_nav::viz_web` (`viz/web/srf_nav_web_plugins.hpp`) | `srf_nav::viz::register_web_plugins(registry, {"slam", "navigation", "mapeditor"});` | `slam`, `navigation`, `mapeditor` |

In the web viewer `navigation` also draws the global / local costmap, plan, local plan, the sent goal and the waypoints on the 2D and 3D views, and owns map clicks (goal, Initialpose Estimate, waypoints: `host.addMapTool`). The 3D tab draws the height-layer costmap (`costmap_voxels`) as volumes, and a goal can be placed there, adjusted in height and heading, then sent (the Qt viewer too). `nav/navigate_to_pose` · `nav/compute_path_to_pose` take an optional `z`. The plugins relay what they read (costmaps, `plan`, `local_plan`, `goal_status`, `slam_status`, `map`, `map_list`, `map_name`, `map_status`, `collision_status`).

The SLAM / Map panel (web, Qt, terminal) shows the SLAM setup that the watched app really runs (`viz/core/slam_config.hpp`): the nodes that publish `odom`, `slam_status` or `map_surface`, their plugins, switched-on bool parameters, inputs and outputs with Hz. Nothing is listed by name in the viewer. A node or app says something about one input with a diagnostic named `<node>: <topic>`. The panel also picks how holes are filled when a map is saved (cartographer `fill_holes_3d` · `fill_holes_2d`). An app that starts SLAM later can offer the service `planned_nodes` (`Empty` → `String`, the `endpoints` · `services` JSON of `srf/apps/<id>`) and answer those nodes' parameter services; the panel then shows the setup as not started.

The web plugins are `srf_viz::web::VizWebPlugin`s: `configure()` adds this repo's `viz/web/www` (`plugins/slam.js`, `slam_config.js`, `navigation.js`, `mapeditor.js`) to the gateway's static folders and attaches the gateway RPCs their panels call — `nav/navigate_to_pose`, `nav/compute_path_to_pose`, `nav/navigate_through_poses`, `nav/compute_path_through_poses`, `nav/cancel`, `nav/list_plugins` (navigation) and `map/load`, `map/save`, `map/delete`, `map/unload`, `map/slam_mode`, `map/image`, `map/image_put`, `map/copy` (slam, mapeditor), `slam/config` (slam). The names and parameters are the ones srf-viz's core used to serve, so the core viewer's click-to-go and cancel (`www/app.js`) keep working once `navigation` is registered.

The **SLAM / Map** panel lists the maps of the robot it is pointed at (`name · origin/id`, with the id of the loaded map) and has a **copy from another robot** button: a popup picks another robot and one of its maps, a name to save it under (the original name by default, `-2`… if it exists), and then **copy and use** (copy, then `map/load` → localization) or **copy only**. The gateway RPC `map/copy` {from: robot tag, name, as} does the copy (`map.yaml`, `map.pgm` and, if there, `map.id`, `markers.yaml`, `surface.ply`, `splats.ply`, `slam_state.bin`) through `get_map_file` / `put_map_file` ([srf-map](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md#map-ids-mapid)). Each robot's `map_list` carries every map with its origin and id (`[{name, origin, id}]`).

![SLAM / Map panel: copy a map from another robot](docs/images/slam-map-copy.png)

Each library is built only where its srf-viz target and `srf_nav::srf_nav` exist. The viewer apps are built inside the srf-viz build, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/srf-nav/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
target_link_libraries(my_viz_web PRIVATE srf_nav::viz_web)   # or srf_nav::viz_qt
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`. Examples: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Layout

```
include/srf_nav/   msgs.hpp · codecs.hpp
                   nodes/ (bt_navigator · planner_server · controller_server · behavior_server · costmap · navigator · velocity_smoother · collision_monitor · frontier_explorer)
                   costmap/ · planners/ · controllers/
src/               implementation, mirroring include/srf_nav/
tests/             srf_nav_tests: test_nav2 · test_nav2_concurrency · test_costmap_filters · test_nav_codecs
                   test_explore · test_nav_parameters · test_nav_3d · test_viz_map_image · test_viz_nav_text
benchmarks/        nav2_bench.cpp (srf_nav2_bench)
viz/               viewer plugins: core/ qt/ web/ (+ web/www/plugins/*.js) tui/ tests/ — see "Viewer plugins"
docs/              nav2/ (stack overview, one page per server, plugins) · navigator · velocity_smoother · collision_monitor
                   frontier_explorer · architecture · messages
```

## Documentation

| Document | Contents |
|---|---|
| [Architecture](docs/architecture.md) · [Messages](docs/messages.md) | Parts, threads, failure and cancel · every field and error code, compared with Nav2 |
| [nav2 overview](docs/nav2/README.md) | Components · data flow · one goal step by step · action and topic names · full example · choosing plugins · compared with ROS 2 Nav2 |
| [bt_navigator](docs/nav2/bt_navigator.md) · [planner_server](docs/nav2/planner_server.md) · [controller_server](docs/nav2/controller_server.md) · [behavior_server](docs/nav2/behavior_server.md) · [costmap](docs/nav2/costmap.md) | One page per node: interface, parameters, behavior, caveats |
| [Global planners](docs/nav2/planners.md) · [Local controllers](docs/nav2/controllers.md) | Built-in plugins and writing your own |
| [navigator](docs/navigator.md) · [velocity_smoother](docs/velocity_smoother.md) · [collision_monitor](docs/collision_monitor.md) | Standalone driving nodes |
| [frontier_explorer](docs/frontier_explorer.md) | Exploration (the map nodes `map_server` · `map_saver` · `map_catalog` moved to [srf-map](https://github.com/dooboostore-robotics/srf-map)) |

## License

MIT — see [LICENSE](LICENSE).
