English · [한국어](planner_server_KO.md)

# planner_server — global path planning

> **Summary**: Handles the `compute_path_to_pose` action by building a path on the global costmap with a planner plugin (Navfn, Theta\*, Smac), and also publishes it on the `plan` topic (latched).

## When to use

- When you need a **path that avoids walls** between two points on the map (bt_navigator calls it).
- When you want to **preview a path** without driving (waypoint preview via `compute_path_through_poses`).
- When you want to load several planning algorithms and **choose one per goal** (`planner_id`).

## Flow diagram

```mermaid
flowchart TD
  A["goal received<br/>(goal, start, use_start, planner_id)"] --> B{"is planner_id<br/>in planners_?<br/>(empty = first by name)"}
  B -- no --> E1["INVALID_PLANNER"]
  B -- yes --> C{"does global_costmap<br/>have a map?"}
  C -- no --> E2["UNKNOWN<br/>'지도가 아직 없다'"]
  C -- yes --> D{"use_start?"}
  D -- yes --> S1["start into costmap frame (TF)"]
  D -- no --> S2["robot pose = costmap.get_robot_pose()"]
  S1 & S2 --> G["goal into costmap frame (TF)"]
  G -- failure --> E3["TF_ERROR"]
  G --> P["plugin.create_plan_3d(costmap, start, goal)"]
  P -- "PlannerError" --> E4["plugin code<br/>(START_OCCUPIED, NO_VALID_PATH …)"]
  P --> Q["point list → Path<br/>last point = goal coordinates<br/>each point's yaw = toward next point<br/>last two points' yaw = goal yaw"]
  Q --> R["result + plan topic (latched)"]
```

## How it works

1. **Plugin setup (constructor)**: for each id in `planner_plugins`, reads `<id>.plugin`, creates it from the registry, and calls `configure(*this, id)`. The plugin declares its `<id>.*` parameters on this node. If `<id>.plugin` is not in the registry, parameter validation fails.
2. **Frame transforms**: if start or goal is in a frame other than the costmap frame (`global_costmap`'s `global_frame`, usually `map`), it is transformed (x, y, yaw, plus the frame's z offset) via TF. An empty frame is treated as the same frame. Without `use_start`, the start height is the robot's TF z.
3. **Plan**: the plugin returns a list of `(x, y, z)` points. With `plan_3d=true` and a costmap with height layers, Navfn, Theta\* and Smac 2D search in 3D; otherwise (other plugins, 2D costmap, or `plan_3d=false`) the 2D path gets an altitude ramp from start z to goal z, proportional to distance. Use `plan_3d=false` for wheeled robots: the 3D search does not see walls that exist only in the 2D map. With `keep_altitude=true`, a goal with z = 0 means "no height" and takes the start height. If the list is empty, the goal point alone is inserted.
4. **Build the Path**: the last point is **replaced by the goal coordinates**, each point's orientation faces the next point, and the last two points take the goal yaw (a vertical 3D segment keeps the previous yaw) (because the controller's goal heading check uses the yaw at the end of the path).
5. **Publish**: on success, publishes `plan` latched along with the result. `planning_time` holds the elapsed seconds.
6. **through_poses**: repeats the above for each waypoint and concatenates the paths. The first segment starts at `start` if `use_start` is set, otherwise at the robot pose; later segments start at the previous waypoint.

## Interface

### Actions (server)

| Name | Type | Description |
|---|---|---|
| `compute_path_to_pose` | `nav2_msgs/ComputePathToPose` | goal: `goal`, `start`, `use_start`, `planner_id` → result: `path`, `planning_time`, `error_code`, `error_msg` |
| `compute_path_through_poses` | `nav2_msgs/ComputePathThroughPoses` | goal: `goals[]`, `start`, `use_start`, `planner_id` |

Error codes (`ComputePathToPoseResult`): `NONE`=0, `UNKNOWN`=200, `INVALID_PLANNER`=201, `TF_ERROR`=202, `START_OUTSIDE_MAP`=203, `GOAL_OUTSIDE_MAP`=204, `START_OCCUPIED`=205, `GOAL_OCCUPIED`=206, `TIMEOUT`=207, `NO_VALID_PATH`=208. The action status is `Succeeded` even on failure, so check `error_code`. When there is no map yet, `error_msg` is `"global_costmap에 지도가 아직 없다"` ("global_costmap has no map yet").

### Services

| Name | Type | Description |
|---|---|---|
| `is_path_valid` | `nav2_msgs/IsPathValid` | Request `path`, `waypoints` (ours) → response `is_valid`, `invalid_pose_indices`: is any point of the path ahead of the robot blocked (lethal or inscribed) on the global costmap now? In-process only |
| `planner_server/list_plugins` | `std_msgs/String` → `std_msgs/String` | JSON `{"current": id, "loaded": [{id, type, description}], "available": [{type, description}]}` |
| `planner_server/set_plugin` | `std_msgs/String` → `std_msgs/String` | Choose the plugin at run time: a loaded id (`GridBased`) or an available type, which is then loaded with id = class name and the parameters `<id>.*`. Used from the next plan (while driving, `navigate_to_pose` plans again every `replanning_period`). A goal that names its own `planner_id` keeps it. Reply: JSON `{"ok": true}` or `{"ok": false, "error": "..."}` |

`is_path_valid` looks from the path point closest to the robot to the one before the last (the last is the goal as asked, which may be blocked). Inscribed cells within 0.3 m of the robot or of one of the request's `waypoints` do not count: planning lets a segment start there too (a robot or a waypoint next to a wall). Without a costmap, a robot pose or path points it answers `is_valid = true`.

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| Out | `plan` (parameter) | `nav_msgs/Path` | `QOS_LATCHED` | Successful path |
| In | `tf`, `tf_static` | | | Frame transforms |

The costmap is not a topic; it is read directly from the `CostmapNode&` passed to the constructor.

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `planner_plugins` | string[] | `["GridBased"]` | Must not be empty | List of planner ids to load (read-only) |
| `<id>.plugin` | string | `"nav2_navfn_planner::NavfnPlanner"` | Must be in the registry | Plugin name for that id (read-only) |
| `<id>.*` | | | | Plugin parameters → [planners.md](planners.md) |
| `plan_topic` | string | `"plan"` | | Path topic |
| `plan_3d` | bool | `true` | | Search height layers in 3D when the costmap has them (changeable at runtime) |
| `keep_altitude` | bool | `false` | | Treat goal z = 0 as "keep the start height" (changeable at runtime) |
| `enable_plan` | bool | `true` | | Publish `plan`. The path in the action result does not depend on it |

## Example

```cpp
#include "srf_nav/nodes/planner_server_node.hpp"

// global_costmap: the std::unique_ptr<srf_nav::CostmapNode> made before (see the nav2 overview)
auto planner = std::make_unique<srf_nav::PlannerServerNode>(
    context, *global_costmap, "planner_server",
    std::map<std::string, srf_engine::ParamValue>{
        {"planner_plugins", std::vector<std::string>{"GridBased", "Theta", "Smac2D", "SmacHybrid"}},
        {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")},
        {"Theta.plugin", std::string("nav2_theta_star_planner::ThetaStarPlanner")},
        {"Smac2D.plugin", std::string("nav2_smac_planner::SmacPlanner2D")},
        {"SmacHybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
        {"SmacHybrid.minimum_turning_radius", 0.2}});

// Can also be called directly, without the action
srf_nav::ComputePathToPoseGoal goal;
goal.goal.header.frame_id = "map";
goal.goal.pose.position = {2.0, 2.0, 0.0};
goal.planner_id = "Theta";
auto result = planner->compute_path(goal);
```

`planner_ids()` lists the loaded ids. To plug in your own planner, see [planners.md](planners.md#writing-your-own).

## Compared with ROS 2 Nav2

- **Same**: actions, the error codes of `compute_path_to_pose`, the `planner_plugins` + `<id>.plugin` structure, plugin name strings.
- **Different**:
  - It does not own a costmap; it takes a reference to a `CostmapNode` created outside.
  - With an empty `planner_id`, it uses the **first plugin by id name (alphabetical)** (not the order listed in `planner_plugins`).
  - The server handles the path ending (last point = goal, last two points' yaw = goal yaw).
  - `compute_path_through_poses` uses the same codes 200–208 (Nav2: 300–309, with `NO_VIAPOINTS_GIVEN`); an empty `goals` gives `NO_VALID_PATH` and publishes an empty `plan`, which clears a previewed path (the viewers' cancel button sends it).
  - Paths carry z; true 3D search needs `voxel_layer` height layers ([planners.md](planners.md#3d-planning)).

## Caveats and limitations

- If the goal cell is blocked, the plugin moves the goal to a nearby free cell within `tolerance` and searches, but the server **puts the last point back at the original goal coordinates**. So the end of the path can land inside an obstacle.
- Planning runs synchronously on the action's own thread, one request at a time: the two actions have their own threads, but only one of them is inside a planner plugin at a time. Using a slow planner (Smac Hybrid, etc.) on a large map delays bt_navigator's replanning by the same amount.
- With `keep_altitude=true` a goal cannot ask for z = 0 (landing). In `compute_path_through_poses`, each later segment starts at the previous goal pose, so 2D waypoints (z = 0) are planned at height 0 after the first one.
- Until a map (`map`) is received, every request fails with `UNKNOWN`.

## Related docs

- [nav2 overview](README.md) · [planners.md](planners.md) · [costmap.md](costmap.md) · [bt_navigator.md](bt_navigator.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md)

## Source locations

- [`include/srf_nav/nodes/planner_server_node.hpp`](../../include/srf_nav/nodes/planner_server_node.hpp)
- [`src/nodes/planner_server_node.cpp`](../../src/nodes/planner_server_node.cpp)
