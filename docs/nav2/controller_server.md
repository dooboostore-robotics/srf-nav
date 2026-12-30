English · [한국어](controller_server_KO.md)

# controller_server — path following (producing velocity)

> **Summary**: Receives a path via the `follow_path` action, computes velocity with a local controller plugin every `controller_frequency` tick, publishes `cmd_vel`, and decides whether the goal has been reached or the robot has stalled.

## When to use

- When a planned path must be **turned into actual wheel velocities and followed** (bt_navigator calls it).
- When you want to swap local controllers (Pure Pursuit, DWB, MPPI, Rotation Shim, or your own).

## Flow diagram

```mermaid
flowchart TD
  T["wait for tick (controller_frequency)<br/>up to 200 ms"] --> X{"canceled?"}
  X -- yes --> XS["cmd_vel 0 · NONE '취소'"]
  X -- no --> PR{"new goal arrived?"}
  PR -- yes --> PRS["NONE '새 경로로 바뀌었다'<br/>(no stop command)"]
  PR -- no --> C{"local costmap and<br/>robot TF available?"}
  C -- no --> W{"within startup_wait since start?"}
  W -- yes --> T
  W -- no --> F1["TF_ERROR"]
  C -- yes --> TP["transform path into costmap frame<br/>(recomputed only when TF changes)"]
  TP --> G{"distance to end ≤ xy_goal_tolerance<br/>and |yaw error| ≤ yaw_goal_tolerance?"}
  G -- yes --> OK["cmd_vel 0 · NONE (arrived)"]
  G -- no --> R{"xy inside, only yaw outside?"}
  R -- yes --> ROT["rotate in place<br/>w = clamp(gain·error, ±final_rotation_speed)"]
  R -- no --> PC{"progress_checker passes?"}
  PC -- no --> F2["FAILED_TO_MAKE_PROGRESS"]
  PC -- yes --> PL["plugin.compute_velocity_commands()"]
  PL -- "ControllerError" --> F3["plugin code<br/>(usually NO_VALID_CONTROL),<br/>after failure_tolerance: PATIENCE_EXCEEDED"]
  PL --> NEAR["within goal_slowdown_dist (0.6 m) of the end and moving forward:<br/>scale v, w by max(0.2, d/goal_slowdown_dist)"]
  NEAR --> PUB["publish_command"]
  ROT --> PUB
  PUB --> T
```

Inside `publish_command`, in order:

```mermaid
flowchart LR
  A["(v, w)"] --> B["speed limit<br/>if speed_limit > 0<br/>absolute: |v| ≤ limit<br/>percentage: v × min(1, limit/100)"]
  B --> C["acceleration limit<br/>if max_*_accel > 0<br/>previous command ± accel·period"]
  C --> D["publish cmd_vel"]
  D --> E["local_plan (every 2 ticks)<br/>feedback (every 4 ticks)"]
```

## How it works

1. **Plugin setup**: for each id in `controller_plugins`, creates the plugin from `<id>.plugin`, passes it the server registry (`set_registry`, used by Rotation Shim to create its primary), then calls `configure(*this, id)`.
2. **Goal start**: if `controller_id` is empty, the **first** entry of `controller_plugins` is used. Empty path → `INVALID_PATH`; if the path frame cannot be transformed into the costmap frame → `TF_ERROR`.
3. **Cycle**: a server timer raises a tick every `1/controller_frequency`, and the execution loop waits for the tick and computes once.
4. **Robot pose and velocity**: pose comes from the local costmap's `get_robot_pose()` (costmap frame → `robot_base_frame` TF); velocity comes from the `twist` of the `odom` topic (linear x, y, z, angular z).
5. **Arrival check**: based on the distance and yaw difference between the robot and the last path point (the goal checker is built into the server). The rest of the path must also be short (≤ 2 × `xy_goal_tolerance`), so a path that passes its own end on the way out is not "arrived". Once reached, the position is remembered: turning at the goal does not lose it.
6. **Final rotation**: if position is within tolerance but heading is off, the server rotates with its own P control without calling the plugin.
7. **Progress checker**: when the robot moves at least `required_movement_radius` or turns at least `required_angle` from the reference pose, a new reference is taken. If that doesn't happen within `movement_time_allowance` seconds of taking a reference, the goal fails. The check also runs during the final rotation, and a new path that replaces the running one (replanning) does not restart it.
8. **Path already driven**: the part behind the robot is cut off before the plugin sees the path. The robot's place on the path is searched forward in steps of 1 m, never backward.
9. **Speed limit**: follows the `speed_limit` topic (published by the costmap's `speed_filter`). Applies to linear velocity only.

### Altitude and sideways motion

- `linear.y` produced by a plugin (DWB with `max_vel_y`, MPPI `Omni`) is published with the same speed limit, acceleration limit and end-of-path slowdown as `linear.x`.
- `max_vel_z > 0` enables altitude following (default `0`: height is ignored). `linear.z = altitude_gain × height error`, clamped to ±`max_vel_z`, towards the path point `altitude_lookahead_dist` ahead (3D distance).
- If that height error exceeds `general_goal_checker.z_goal_tolerance`, the robot only climbs or descends (no forward motion) until it is back within it.
- Arrival then also needs the height within tolerance, and vertical movement counts as progress.
- With a `voxel_layer` local costmap, plugins check collision in the layer at the robot's height.

## Interface

### Actions (server)

| Name | Type | Goal acceptance |
|---|---|---|
| `follow_path` | `nav2_msgs/FollowPath` | Always accepted. Accepting preempts the goal in progress |

| Goal field | Use |
|---|---|
| `path` | Path to follow (an empty `header.frame_id` is treated as the costmap frame) |
| `controller_id` | Plugin id (empty = first) |
| `goal_checker_id` | **Ignored** (there is only one goal checker) |

Feedback: `distance_to_goal` (straight-line distance to the end point), `speed` (linear velocity published).

Result error codes (`FollowPathResult`): `NONE`=0, `UNKNOWN`=100, `INVALID_CONTROLLER`=101, `TF_ERROR`=102, `INVALID_PATH`=103, `PATIENCE_EXCEEDED`=104 (after `failure_tolerance`), `FAILED_TO_MAKE_PROGRESS`=105, `NO_VALID_CONTROL`=106. On failure the server publishes `cmd_vel` 0 once. The `error_msg` for cancel is `"취소"` ("canceled") and for preemption by a new goal is `"새 경로로 바뀌었다"` ("switched to a new path").

### Topics

| Direction | Name (parameter) | Type | QoS | Description |
|---|---|---|---|---|
| In | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` | Current velocity |
| In | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | 0 = no limit |
| Out | `cmd_vel` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_CMD_VEL` (dropped once older than 0.3 s) | Velocity command |
| Out | `local_plan` (`local_plan_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` | Short predicted trajectory seen by the plugin |

### Services

| Name | Type | Description |
|---|---|---|
| `controller_server/list_plugins` | `std_msgs/String` → `std_msgs/String` | JSON `{"current": id, "loaded": [{id, type, description}], "available": [{type, description}]}` |
| `controller_server/set_plugin` | `std_msgs/String` → `std_msgs/String` | Choose the plugin at run time: a loaded id (`FollowPath`) or an available type, which is then loaded with id = class name and the parameters `<id>.*`. Used from the next control tick, also while driving. A goal that names its own `controller_id` keeps it. Reply: JSON `{"ok": true}` or `{"ok": false, "error": "..."}` |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `controller_plugins` | string[] | `["FollowPath"]` | Must not be empty | List of plugin ids (read-only) |
| `<id>.plugin` | string | `"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"` | Must be in the registry | → [controllers.md](controllers.md) (read-only) |
| `controller_frequency` | double | `20.0` | > 0 | Compute rate (Hz; a change through `set_parameters` rebuilds the tick timer) |
| `odom_topic` | string | `"odom"` | | Read-only |
| `cmd_vel_topic` | string | `"cmd_vel"` | | `cmd_vel_nav` when using a mux |
| `local_plan_topic` | string | `"local_plan"` | | |
| `speed_limit_topic` | string | `"speed_limit"` | | Read-only |
| `final_rotation_gain` | double | `1.5` | > 0 | Final rotation P gain |
| `final_rotation_speed` | double | `0.8` | > 0 | Final rotation max angular velocity (rad/s) |
| `max_linear_accel` | double | `0.0` | ≥ 0 | 0 = no acceleration limit (m/s²) |
| `max_angular_accel` | double | `0.0` | ≥ 0 | 0 = no acceleration limit (rad/s²) |
| `goal_slowdown_dist` | double | `0.6` | ≥ 0 | Closer to the end than this it drives slower, down to 20 % (m); 0 = never. Lower it when a new goal comes all the time, as when following another robot |
| `general_goal_checker.xy_goal_tolerance` | double | `0.25` | > 0 | Arrival distance (m) |
| `general_goal_checker.yaw_goal_tolerance` | double | `0.25` | > 0 | Arrival angle (rad) |
| `max_vel_z` | double | `0.0` | ≥ 0 | Max `linear.z` (m/s); 0 = no altitude control |
| `altitude_gain` | double | `1.0` | > 0 | P gain on height error |
| `altitude_lookahead_dist` | double | `0.5` | ≥ 0 | How far ahead on the path to take the target height (m) |
| `general_goal_checker.z_goal_tolerance` | double | `0.15` | > 0 | Height tolerance (m), used when `max_vel_z > 0` |
| `progress_checker.required_movement_radius` | double | `0.5` | > 0 | Moving this far counts as "progress" (m) |
| `progress_checker.movement_time_allowance` | double | `10.0` | > 0 | How long to tolerate no progress (s) |
| `progress_checker.required_angle` | double | `0.5` | > 0 | Turning this far also counts as "progress" (rad) |
| `failure_tolerance` | double | `0.0` | ≥ 0 or −1 | How long a plugin may fail with `NO_VALID_CONTROL` before the goal fails (s): the server publishes 0 velocity and tries again with the next costmap, then fails with `PATIENCE_EXCEEDED`. 0 = fail at once, −1 = never (as in Nav2). The reason is logged once a second, a new path does not restart the time, and the progress checker keeps running meanwhile |
| `startup_wait` | double | `1.0` | ≥ 0 | How long to wait for costmap and TF after a goal starts (s) |
| `enable_cmd_vel` · `enable_local_plan` | bool | `true` | | Publish that topic. Without `cmd_vel` the robot stands but the goal stays alive |

## Example

```cpp
#include "srf_nav/nodes/controller_server_node.hpp"

// local_costmap: the std::unique_ptr<srf_nav::CostmapNode> made before (see the nav2 overview)
auto controller = std::make_unique<srf_nav::ControllerServerNode>(
    context, *local_costmap, "controller_server",
    std::map<std::string, srf_engine::ParamValue>{
        {"controller_plugins", std::vector<std::string>{"FollowPath"}},
        {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
        {"FollowPath.desired_linear_vel", 0.20},
        {"FollowPath.lookahead_dist", 0.35},
        {"cmd_vel_topic", std::string("cmd_vel_nav")},
        {"controller_frequency", 50.0},
        {"general_goal_checker.xy_goal_tolerance", 0.20},
        {"general_goal_checker.yaw_goal_tolerance", 0.35}});
```

To follow a path to the end on the same thread without the action, call `controller->follow_path(goal)` (blocking).

## Compared with ROS 2 Nav2

- **Same**: the action and its error codes (100–106), `controller_plugins` + `<id>.plugin`, the `progress_checker.*` and `general_goal_checker.*` names, and the SpeedLimit convention (0 = none, `percentage`).
- **Different**:
  - The goal checker and progress checker are not plugins; **one of each is fixed inside the server**.
  - When position is right but heading is off, **the server itself rotates in place** (in Nav2 the plugin handles it).
  - The rule that slows down within 0.6 m of the end is built into the server (`goal_slowdown_dist`).
  - The percentage speed limit scales **the computed linear velocity**, not "a percentage of max speed". Angular velocity is not limited.
  - Acceleration limits (`max_*_accel`) can be applied in the server (leave them at 0 when using velocity_smoother).

## Caveats and limitations

- A newer path still waiting in the queue also preempts the running one.
- When preempted by a new goal, it does not publish `cmd_vel` 0 (because the new goal will continue publishing velocity right away). If that new goal then fails immediately, the failure publishes the 0.
- If `odom` doesn't arrive, the plugin receives zero velocity (which can make DWB, which uses acceleration limits, or RPP's rotation behave oddly).
- The arrival check is based on the **last path point**. Without planner_server, which sets the path's end yaw to the goal yaw, the heading check may not behave as intended.

## Related docs

- [nav2 overview](README.md) · [controllers.md](controllers.md) · [costmap.md](costmap.md) · [bt_navigator.md](bt_navigator.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md) — velocity_smoother · collision_monitor · twist_mux

## Source locations

- [`include/srf_nav/nodes/controller_server_node.hpp`](../../include/srf_nav/nodes/controller_server_node.hpp)
- [`src/nodes/controller_server_node.cpp`](../../src/nodes/controller_server_node.cpp)
