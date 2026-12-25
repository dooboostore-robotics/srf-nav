English · [한국어](behavior_server_KO.md)

# behavior_server — recovery behaviors (spin, back up, wait)

> **Summary**: Provides three actions: `spin` (rotate in place), `backup` (drive backward), and `wait`. It publishes velocity on `cmd_vel_nav` and uses `odom` to measure how far it has turned or traveled.

## When to use

- To **get unstuck** when bt_navigator fails to follow a path (called automatically).
- When you need a simple motion yourself, such as "half a turn in place" or "30 cm backward".

## Flow diagram

```mermaid
flowchart TD
  S["goal received"] --> L{"every 50 ms"}
  L --> C{"canceled?"}
  C -- yes --> Z1["cmd_vel 0 · '취소'"]
  C -- no --> T{"elapsed ≥ time_allowance?"}
  T -- yes --> Z2["cmd_vel 0 · TIMEOUT"]
  T -- no --> D{"target amount reached?<br/>(spin: accumulated rotation ≥ |target_yaw|<br/>backup: accumulated distance ≥ |backup_dist|)"}
  D -- yes --> Z3["cmd_vel 0 · NONE"]
  D -- no --> K{"body would hit a wall?<br/>(local costmap + footprint)"}
  K -- yes --> Z4["cmd_vel 0 · COLLISION_AHEAD / COLLISION"]
  K -- no --> P["publish velocity<br/>spin: w = ±max_ang<br/>backup: v = −|backup_speed|"]
  P --> O["update accumulated amount from odom · feedback"]
  O --> L
```

## How it works

- **spin**: keeps publishing angular velocity `max_ang` in the direction of the sign of `target_yaw`. Each cycle it adds the (absolute) change in `odom` yaw and stops when the total reaches `|target_yaw|`.
- **backup**: publishes linear velocity `−|backup_speed|`. It adds up the distance moved in `odom` position and stops when it reaches `|backup_dist|`.
- **collision check** (spin, backup): only when the node was built with the local costmap **and** that costmap has a `footprint`. It simulates the motion for up to `simulate_ahead_time` (but no further than the remaining angle or distance) and aborts if the outline touches a 254 cell (in the robot's height layer, if any).
- **wait**: publishes only feedback (`time_left`) for `wait_duration` seconds, then publishes `cmd_vel` 0 once.
- In every case (success, timeout, collision, cancel), it publishes `cmd_vel` 0 when it ends.

## Interface

### Actions (server)

| Name | Type | Goal (default) | Feedback | Error codes |
|---|---|---|---|---|
| `spin` | `nav2_msgs/Spin` | `target_yaw` (π), `time_allowance` (10 s) | `angular_distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=402, `COLLISION_AHEAD`=403 |
| `backup` | `nav2_msgs/BackUp` | `backup_dist` (0.3 m), `backup_speed` (0.1 m/s), `time_allowance` (10 s) | `distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=412, `COLLISION`=413 |
| `wait` | `nav2_msgs/Wait` | `wait_duration` (1 s) | `time_left` | `NONE`=0 |

Cancellation ends with action status `Canceled` and `error_msg="취소"` ("canceled").

### Topics

| Direction | Name (parameter) | Type | QoS |
|---|---|---|---|
| In | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` |
| Out | `cmd_vel_nav` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `cmd_vel_topic` | string | `"cmd_vel_nav"` | | Topic to publish velocity on |
| `odom_topic` | string | `"odom"` | | Read-only |
| `max_ang` | double | `1.0` | > 0 | spin angular velocity (rad/s) |
| `max_lin` | double | `0.1` | > 0 | Declared but **unused** (backup uses the goal's `backup_speed`) |
| `simulate_ahead_time` | double | `2.0` | ≥ 0 | Collision look-ahead (s) |
| `enable_cmd_vel` | bool | `true` | | Publish the velocity; off = recovery does not move the robot |

Pass the local costmap to enable the check: `BehaviorServerNode(context, local_costmap, "behavior_server", params)`.

## Example

```cpp
#include "srf_nav/nodes/behavior_server_node.hpp"

auto behavior = std::make_unique<srf_nav::BehaviorServerNode>(
    context, "behavior_server",
    std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_topic", std::string("cmd_vel_nav")}});

// Spin half a turn directly
srf_engine::ActionClient<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>
    spin(context, srf_nav::SPIN_ACTION);
srf_nav::SpinGoal goal;
goal.target_yaw = 3.14159;
goal.time_allowance = 8.0;
spin.send_goal(goal)->result(10.0);
```

## Compared with ROS 2 Nav2

- **Same**: action names.
- **Different**:
  - Error code values: 400–403 (`spin`) and 410–413 (`backup`) here, 700–703 and 710–714 in Nav2 (Jazzy). Compare with the constants, not with numbers.
  - Field names of `backup` and `wait`: `backup_dist`, `backup_speed`, `wait_duration` (Nav2: `target`, `speed`, `time`); all fields: [messages](../messages.md#spin--backup--wait).
  - In Nav2 recovery behaviors are plugins (`behavior_plugins`); here the three are **fixed** (no drive_on_heading or assisted_teleop).
  - Collision checking needs both the local costmap constructor and a `footprint`; with only `robot_radius` there is none (`collision_monitor` downstream still blocks).
  - Progress is measured from the `odom` topic, not TF.

## Caveats and limitations

- If no `odom` has been received by the time the goal starts, the accumulated amount never grows and the goal **always ends in a timeout**.
- The three actions are separate action servers, so if goals arrive at the same time they can publish `cmd_vel` simultaneously. Normally only bt_navigator calls them, one at a time, so this is not a problem.

## Related docs

- [nav2 overview](README.md) · [bt_navigator.md](bt_navigator.md)
- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md) — collision_monitor · twist_mux

## Source locations

- [`include/srf_nav/nodes/behavior_server_node.hpp`](../../include/srf_nav/nodes/behavior_server_node.hpp)
- [`src/nodes/behavior_server_node.cpp`](../../src/nodes/behavior_server_node.cpp)
