English · [한국어](collision_monitor_KO.md)

# collision_monitor — the last safety stage (checks velocity commands against lidar)

> **Summary**: Checks the velocity command just before it reaches the hardware against **lidar points + polygons/circles around the robot**. A zone can change its shape with the velocity (`velocity_polygon`). If an obstacle is inside a zone, it stops (`stop`), slows down (`slowdown`), or limits (`limit`) the command before publishing it on `cmd_vel`. A minimal version of nav2's `collision_monitor`.

## When to use

- When the robot must react to obstacles not on the map (people, boxes) **independently of the planner**.
- When you want to avoid hitting walls even during teleoperation.
- When you want the robot to **stop safely** if a sensor drops out (`source_timeout`).

## Flow diagram

```mermaid
flowchart LR
    I["cmd_vel_mux<br/>(velocity command)"] --> C[collision_monitor]
    S["scan<br/>(LaserScan)"] --> C
    TF["tf / tf_static"] --> C
    TP["cmd_vel_teleop<br/>(detects human control)"] -.-> C
    C -- "cmd_vel" --> HW[hardware]
    C -- "collision_status<br/>(String, latched)" --> UI[viewer / logs]
```

Default zones seen from above the robot (in `base_footprint`, x = forward):

```mermaid
flowchart TB
    subgraph PolygonSlow["PolygonSlow (slowdown): x 0~0.5, y ±0.2"]
      subgraph PolygonStop["PolygonStop (stop): x 0~0.3, y ±0.15"]
        R((robot origin))
      end
    end
```

```mermaid
flowchart TD
    A[cmd_vel_in arrives] --> E{enabled?}
    E -- no --> PASS[pass through as is<br/>status disabled]
    E -- yes --> T{"ignore_collision_during_teleop and<br/>teleop within teleop_timeout?"}
    T -- yes --> PASS2[pass through as is<br/>status teleop]
    T -- no --> F{"have all sources sent an observation<br/>within source_timeout?"}
    F -- no --> STOP["publish 0<br/>no fresh observation: stop"]
    F -- yes --> P[check each zone for at least min_points points]
    P --> ESC[apply escape exceptions on stop]
    ESC --> BEST[pick the slowest result] --> OUT[publish cmd_vel + status]
```

## How it works

1. **Build observations**: for each source in `observation_sources`, receives a `LaserScan` and builds a list of 2D points transformed via TF into `base_frame_id`. Points closer than `range_min`, farther than `min(range_max, max_observation_range)`, or infinite are dropped. Scans whose TF lookup fails are dropped. If the scan stamp is 0, the current time is used.
2. **Freshness check**: when a command arrives, if any source has no observation or one older than `source_timeout` seconds, it **always publishes 0**.
3. **Zone check**: for each enabled zone, if at least `min_points` points fall inside, that zone's action applies.
   - `stop` → (0, 0)
   - `slowdown` → linear and angular velocity × `slowdown_ratio`
   - `limit` → clamp to `±linear_limit`, `±angular_limit`
   - `approach` → currently handled the same as `slowdown` (no time-to-collision computation as in nav2)
   - A `velocity_polygon` zone first picks its shape by the command ([below](#zones-that-depend-on-the-velocity)).
4. **Escape exceptions** (only when a `stop` zone blocks; never for `velocity_polygon`):
   - If a front zone (one whose shape has a corner at x > 0) blocks and the command is **reverse**, reversing is allowed at `reverse_escape_ratio`.
   - If the command is an **in-place rotation** (linear velocity ≈ 0) and the nearest point is at least `rotation_clearance` away, rotation is allowed at angular velocity × `rotation_escape_ratio`.
   (These let a robot that stopped in front of a wall get out.)
5. **Pick the result**: among all zone results, publishes the one with the smallest absolute linear velocity (on a tie, the smaller angular velocity).
   - **Sideways commands** (`linear.y ≠ 0`): the points are rotated so the direction of travel counts as "forward", and the resulting speed ratio applies to `linear.x` and `linear.y`. The zones are not rotated, so this is approximate for elongated ones. `velocity_polygon` zones see the points as they are.
   - `linear.z` passes through unchecked (set to 0 only for "no fresh observation").
6. **Teleop bypass**: with `ignore_collision_during_teleop=true`, checking is turned off while `teleop_topic` (or a topic in `ignore_topics`) has received a command within the last `teleop_timeout` seconds (the command itself still comes from `cmd_vel_in_topic`; the teleop topic is used only to know that "a human is driving").
7. **Status**: publishes strings such as `"enabled"`, `"disabled"`, `"enabled | PolygonStop: stop"`, `"enabled | no fresh observation: stop"`, `"enabled | teleop: collision check off"`, latched, **only when they change**.

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `cmd_vel_in_topic` (default `cmd_vel_mux`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Command to check |
| In | value of `<source>.topic` (default `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | Observations |
| In | value of `teleop_topic` (default `cmd_vel_teleop`) | `geometry_msgs/Twist` | `QOS_COMMAND` | Human control detection |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | Scan → body transform |
| Out | value of `cmd_vel_out_topic` (default `cmd_vel`) | `geometry_msgs/Twist` | `QOS_CMD_VEL` (dropped once older than 0.3 s) | Safe command |
| Out | value of `status_topic` (default `collision_status`) | `std_msgs/String` | `QOS_LATCHED` | Status string |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `base_frame_id` | string | `"base_footprint"` | | Zone frame |
| `cmd_vel_in_topic` | string | `"cmd_vel_mux"` | | Read-only |
| `cmd_vel_out_topic` | string | `"cmd_vel"` | | |
| `teleop_topic` | string | `"cmd_vel_teleop"` | | Read-only |
| `status_topic` | string | `"collision_status"` | | |
| `source_timeout` | double | `2.0` | > 0 | Stop if observations are older than this (s) |
| `teleop_timeout` | double | `0.5` | > 0 | How long human control is considered active (s) |
| `max_observation_range` | double | `1.5` | > 0 | Points farther than this are ignored (m) |
| `reverse_escape_ratio` | double | `0.3` | 0~1 | Reverse ratio allowed when the front is blocked |
| `rotation_clearance` | double | `0.22` | ≥ 0 | Minimum distance for allowing in-place rotation (m) |
| `rotation_escape_ratio` | double | `0.5` | 0~1 | In-place rotation ratio allowed |
| `enabled` | bool | `true` | | When off, commands pass through as is (changeable at runtime) |
| `ignore_collision_during_teleop` | bool | `false` | | Disable checking during human control |
| `ignore_topics` | string[] | `[]` | | Extra `Twist` topics treated like `teleop_topic` (read-only) |
| `slowdown_rotation` | bool | `true` | | `false`: slowdown zones do not scale in-place rotation |
| `polygons` | string[] | `["PolygonStop", "PolygonSlow"]` | | List of zone names (read-only) |
| `observation_sources` | string[] | `["scan"]` | | List of source names (read-only) |
| `enable_cmd_vel` · `enable_collision_status` | bool | `true` | | Publish that topic. Without `cmd_vel` the robot stands (one zero is sent first); to turn off only the check, use `enabled` |

Per zone (`<zone>.` prefix):

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `type` | string | `PolygonStop`/`PolygonSlow`: `"polygon"`, others: `"circle"` | `polygon`·`circle`·`velocity_polygon` | `velocity_polygon` is chosen at construction: it cannot be switched to or from while running |
| `points` | double[] | Stop: `[0.3, 0.15, 0.3, -0.15, 0.0, -0.15, 0.0, 0.15]`<br/>Slow: `[0.5, 0.2, 0.5, -0.2, 0.0, -0.2, 0.0, 0.2]`<br/>others: `[]` | Empty or at least 3 x,y pairs | `[x1, y1, x2, y2, …]` |
| `radius` | double | `0.3` | > 0 | Circle radius |
| `action_type` | string | Stop: `"stop"`, Slow: `"slowdown"`, others: `"stop"` | `stop`·`slowdown`·`limit`·`approach` | |
| `min_points` | int | `4` | > 0 | Reacts only when this many points are inside |
| `slowdown_ratio` | double | `0.3` | 0~1 | |
| `linear_limit` | double | `0.1` | ≥ 0 | For `limit` (m/s) |
| `angular_limit` | double | `0.5` | ≥ 0 | For `limit` (rad/s) |
| `enabled` | bool | `true` | | Turn the zone on/off |

Only when `type` is `velocity_polygon` (names and meaning of Nav2):

| Name | Type | Default | Description |
|---|---|---|---|
| `<zone>.velocity_polygons` | string[] | required | Sub-polygon names, in the order they are tried (read-only) |
| `<zone>.holonomic` | bool | `false` | `false`: `linear_min`/`linear_max` are compared with `linear.x` (negative = reverse). `true`: with the speed √(x² + y²), and the direction counts too (read-only) |
| `<zone>.<sub>.points` | double[] | required | Its shape, `[x1, y1, x2, y2, …]` (`<zone>.points` is not used) |
| `<zone>.<sub>.linear_min` · `linear_max` | double | required | m/s, both ends included |
| `<zone>.<sub>.theta_min` · `theta_max` | double | required | rad/s, both ends included |
| `<zone>.<sub>.direction_start_angle` · `direction_end_angle` | double | `-π` · `π` | Only with `holonomic`: direction of travel (rad). Start > end goes across ±π |

Per source: `<source>.topic` (string, default: the source name, read-only).

Every per-zone value above is read on each command, so a change through `collision_monitor/set_parameters` applies to the next command.

## Zones that depend on the velocity

A front zone does not see the rear corners, which swing out when the robot turns in place. A `velocity_polygon` zone takes the first sub-polygon whose ranges hold the command, and only checks that one. **When none holds it, the robot stops** (status `<zone>: velocity not covered: stop`), as in Nav2, so the last one should cover everything.

Nav2 has no exceptions: `stop` zeroes the whole command, also a turn away from the wall. With one shape for both turns the robot is therefore trapped beside a wall. Give each direction its own sub-polygon, with what the body sweeps in that turn only. The shapes below are a body of x −0.197…0.069, y ±0.133 (a differential-drive robot with its axis near the front) plus its four corners turned by 20°:

```yaml
collision_monitor:
  polygons: [PolygonStop, PolygonSlow, Turn]
  Turn:
    type: velocity_polygon
    action_type: stop
    velocity_polygons: [left, right, other]
    left:    # corners swing out: rear right to the right, front left to the left
      points: [0.069, 0.133, 0.019, 0.149, -0.197, 0.133, -0.231, 0.058, -0.197, -0.133, -0.140, -0.192, 0.069, -0.133, 0.110, -0.101]
      linear_min: -0.02
      linear_max: 0.02
      theta_min: 0.01
      theta_max: 10.0
    right:   # the mirror image
      points: [0.069, -0.133, 0.019, -0.149, -0.197, -0.133, -0.231, -0.058, -0.197, 0.133, -0.140, 0.192, 0.069, 0.133, 0.110, 0.101]
      linear_min: -0.02
      linear_max: 0.02
      theta_min: -10.0
      theta_max: -0.01
    other:   # driving: the front zones do the work, this is the body itself
      points: [0.069, 0.133, -0.197, 0.133, -0.197, -0.133, 0.069, -0.133]
      linear_min: -10.0
      linear_max: 10.0
      theta_min: -10.0
      theta_max: 10.0
```

- The angle (20° here) has to cover the turn made until the robot stands still: angular speed × delay + braking. Larger is safer and blocks more often.
- The shapes include the body: if the lidar sees parts of the robot itself (an arm, a mast) at `min_points` or more points, the robot stops for good. Leave that place out of the shapes.
- Between two close walls both turns can be blocked; driving forward or back is then the way out.
- `rotation_clearance` and the reverse escape stay for the other zones. They do not weaken a `velocity_polygon`: each zone is judged alone and the slowest result wins. `slowdown_rotation` does not apply to it either.
- With such a zone for both turns, set `rotation_clearance: 0.0` and `rotation_escape_ratio: 1.0`. The front `stop` zone then no longer judges turns in place by one distance, and the shapes above do it alone. Without a `velocity_polygon` for turns, never set it to 0.

Measured with this body, `slowdown_rotation: false` and a front zone of x 0…0.13, y ±0.14: 300 made-up scenes with one straight wall 0.5–10.5 cm from the body, asked to turn 90° in place.

| | touched the wall | finished | stopped | could turn neither way after stopping |
|---|---|---|---|---|
| front zone only | 52 | 176 | 72 | 72 |
| + `Turn` | 0 | 175 | 125 | 73 |
| + `Turn`, `rotation_clearance` 0, `rotation_escape_ratio` 1 | 1 | 204 | 95 | 8 |

## Example

```cpp
#include "srf_nav/nodes/collision_monitor_node.hpp"

nodes.push_back(std::make_unique<srf_nav::CollisionMonitorNode>(
    context, "collision_monitor",
    std::map<std::string, srf_engine::ParamValue>{
        {"cmd_vel_in_topic", std::string("cmd_vel_smoothed")},
        {"polygons", std::vector<std::string>{"PolygonStop", "Around"}},
        {"Around.type", std::string("circle")},
        {"Around.radius", 0.6},
        {"Around.action_type", std::string("limit")},
        {"Around.linear_limit", 0.15},
        {"ignore_collision_during_teleop", true},
    }));
```

To turn it off/on at runtime, change `enabled` via `collision_monitor/set_parameters` ([parameter services](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README.md#parameter-services)).

## Differences from ROS 2

- Only `LaserScan` observation sources are accepted (no PointCloud or Range).
- The `approach` action is handled like `slowdown`, without time-to-collision computation.
- There is no dynamic zone input over a topic (`polygon_sub_topic`).
- `velocity_polygon`: `points` is a flat number list instead of a string.
- Instead, `polygon` and `circle` zones have **reverse and in-place rotation escape exceptions** and a **bypass during human control**.
- Output is published only when a command comes in (no timer of its own).

## Caveats and limitations

- The zone list (`polygons`), sources, and the subscribed topic names (`cmd_vel_in_topic`, `teleop_topic`, `ignore_topics`, `<source>.topic`) are read-only: they are fixed at construction. Everything else, including each zone's shape, radius, action and limits, can be changed at runtime.
- In the status string, `limit` and `approach` are also shown as `"slowdown"`.
- Points closer than the lidar's `range_min` are not seen by any zone.
- Without a TF between the scan and the body (`base_footprint → base_scan`), no observations are produced and the robot **stays stopped**. Check [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher.md) first.
- Scans received while `enabled=false` are dropped, so right after re-enabling it may briefly stop with "no fresh observation".

## Related docs

- [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux.md) → [velocity_smoother](velocity_smoother.md) → **collision_monitor** → hardware
- [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker.md) — keepout and speed zones on the map (used at the planning stage)
- [nav2](nav2/README.md)

## Source locations

- [`include/srf_nav/nodes/collision_monitor_node.hpp`](../include/srf_nav/nodes/collision_monitor_node.hpp)
- [`src/nodes/collision_monitor_node.cpp`](../src/nodes/collision_monitor_node.cpp)
