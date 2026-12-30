English · [한국어](messages_KO.md)

# Messages

The message types this repository defines, in [`srf_nav/msgs.hpp`](../include/srf_nav/msgs.hpp). Names follow Nav2's `nav2_msgs`; "In Nav2" compares with ROS 2 Jazzy. Types that are not here (`PoseStamped`, `Path`, …) are srf-engine's. Units: m, rad, s; times are `double` seconds, not `Duration`.

```mermaid
classDiagram
  class NavigateToPoseGoal {
    PoseStamped pose
    string behavior_tree
  }
  class ComputePathToPoseGoal {
    PoseStamped goal
    PoseStamped start
    string planner_id
    bool use_start
  }
  class ComputePathToPoseResult {
    Path path
    double planning_time
    int error_code
    string error_msg
  }
  class FollowPathGoal {
    Path path
    string controller_id
    string goal_checker_id
  }
  class FollowPathResult {
    int error_code
    string error_msg
  }
  class NavigateToPoseResult {
    int error_code
    string error_msg
  }
  NavigateToPoseGoal ..> ComputePathToPoseGoal : pose becomes goal
  ComputePathToPoseGoal ..> ComputePathToPoseResult : planner_server
  ComputePathToPoseResult ..> FollowPathGoal : path
  FollowPathGoal ..> FollowPathResult : controller_server
  FollowPathResult ..> NavigateToPoseResult : error_code
```

## Which ones cross the network

| Name | Between apps? | Wire codec |
|---|---|---|
| `navigate_to_pose` · `navigate_through_poses` · `compute_path_to_pose` · `compute_path_through_poses` | yes | `register_codecs()`; the bytes are pinned by `tests/test_nav_codecs.cpp` |
| `backup` · `spin` · the topic `speed_limit` | yes | `register_codecs()` (topic kind 63): a control room backs a robot of another App up, turns it and slows it down |
| `follow_path` · `wait` · `is_path_valid` | **no**, only inside one `Context` | none |

There is no version field in these messages: when a field is added, rebuild every app that sends or receives it.

Every action result has `error_code` (`int`, `NONE` = 0) and `error_msg` (`string`, in Korean). A failed goal still has action status `Succeeded`, so read `error_code`.

## `navigate_to_pose` · `navigate_through_poses`

| Goal field | Type | Meaning | In Nav2 |
|---|---|---|---|
| `pose` (`navigate_to_pose`) | `PoseStamped` | Where to go | same |
| `poses` (`navigate_through_poses`) | `PoseStamped[]` | Waypoints in order; empty is refused with `UNKNOWN` | same |
| `behavior_tree` | `string` | Ignored | same (file name) |

| Feedback field | Type | Unit | Meaning | In Nav2 |
|---|---|---|---|---|
| `current_pose` | `PoseStamped` | m | Robot in `global_frame` | same |
| `navigation_time` | `double` | s | Since the goal started | `Duration` |
| `distance_remaining` | `double` | m | **Straight line** to the (last) goal | path length |
| `number_of_recoveries` | `int` | — | Always 0 for `navigate_through_poses` | same |
| `current_waypoint` | `uint32` | — | `navigate_through_poses` only: index of the waypoint it is driving to | `number_of_poses_remaining` |

| Result code | Value | Meaning |
|---|---|---|
| `UNKNOWN` | 9000 | No answer from a server; for `navigate_through_poses` also a planning failure |
| `FAILED_TO_LOAD_BEHAVIOR_TREE` · `TF_ERROR` · `TIMEOUT` | 9001 · 9002 · 9003 | Defined, not sent today |

A planning failure of `navigate_to_pose` is passed on with the planner's code (2xx), a following failure with the controller's (1xx). Nav2 has only `NONE` in these two actions.

## `compute_path_to_pose` · `compute_path_through_poses`

| Goal field | Type | Default | Meaning | In Nav2 |
|---|---|---|---|---|
| `goal` (`…_to_pose`) | `PoseStamped` | — | Where the path ends | same |
| `goals` (`…_through_poses`) | `PoseStamped[]` | — | Waypoints in order | same |
| `start` | `PoseStamped` | — | Used only with `use_start` | same |
| `planner_id` | `string` | empty | Id in `planner_plugins`; empty = the first by name | same |
| `use_start` | `bool` | `false` | `false`: start at the robot | same |

No feedback fields.

| Result field | Type | Unit | Meaning | In Nav2 |
|---|---|---|---|---|
| `path` | `Path` | m | In the costmap's frame | same |
| `planning_time` | `double` | s | Time the planning took | `Duration` |

| Code | Value | Code | Value |
|---|---|---|---|
| `UNKNOWN` (also: no map yet) | 200 | `START_OCCUPIED` | 205 |
| `INVALID_PLANNER` | 201 | `GOAL_OCCUPIED` | 206 |
| `TF_ERROR` | 202 | `TIMEOUT` | 207 |
| `START_OUTSIDE_MAP` | 203 | `NO_VALID_PATH` | 208 |
| `GOAL_OUTSIDE_MAP` | 204 | | |

Both actions use these values. In Nav2 `compute_path_through_poses` has its own, 300–309.

## `follow_path`

| Part | Field | Type | Unit | Meaning | In Nav2 |
|---|---|---|---|---|---|
| Goal | `path` | `Path` | m | Path to follow | same |
| Goal | `controller_id` | `string` | — | Id in `controller_plugins`; empty = the first in the list | same |
| Goal | `goal_checker_id` | `string` | — | Ignored | same; Nav2 also has `progress_checker_id` |
| Feedback | `distance_to_goal` | `double` | m | Straight line to the end of the path | `float32` |
| Feedback | `speed` | `double` | m/s | `linear.x` that was published | `float32` |

| Code | Value | When |
|---|---|---|
| `UNKNOWN` | 100 | controller_server did not answer (set by bt_navigator) |
| `INVALID_CONTROLLER` | 101 | No plugin with that id |
| `TF_ERROR` | 102 | The path's frame, the robot pose or the local costmap is missing |
| `INVALID_PATH` | 103 | Empty path |
| `PATIENCE_EXCEEDED` | 104 | No valid control for `failure_tolerance` |
| `FAILED_TO_MAKE_PROGRESS` | 105 | The progress checker gave up |
| `NO_VALID_CONTROL` | 106 | The plugin found no velocity |

## `spin` · `backup` · `wait`

| Action | Goal field | Type | Default | Unit | In Nav2 |
|---|---|---|---|---|---|
| `spin` | `target_yaw` | `double` | π | rad | same |
| `backup` | `backup_dist` | `double` | 0.3 | m | `target` (`Point`) |
| `backup` | `backup_speed` | `double` | 0.1 | m/s | `speed` |
| `spin`, `backup` | `time_allowance` | `double` | 10 | s | `Duration` |
| `wait` | `wait_duration` | `double` | 1 | s | `time` (`Duration`) |

| Action | Feedback | Codes | In Nav2 |
|---|---|---|---|
| `spin` | `angular_distance_traveled` (rad), `total_elapsed_time` (s) | `UNKNOWN` 400 · `TF_ERROR` 401 · `TIMEOUT` 402 · `COLLISION_AHEAD` 403 | 700 · 702 · 701 · 703 |
| `backup` | `distance_traveled` (m), `total_elapsed_time` (s) | `UNKNOWN` 410 · `TF_ERROR` 411 · `TIMEOUT` 412 · `COLLISION` 413 | 710 · 712 · 711 · 714 (`COLLISION_AHEAD`) |
| `wait` | `time_left` (s) | `UNKNOWN` 420 | — |

In Nav2 `total_elapsed_time` is in the result.

## Service `is_path_valid`

| Part | Field | Type | Meaning | In Nav2 |
|---|---|---|---|---|
| Request | `path` | `Path` | Path in the global costmap's frame | same |
| Request | `waypoints` | `PoseStamped[]` | Goals in the middle of the path; the inflation next to them does not count as blocked | — |
| Response | `is_valid` | `bool` | No blocked point from the robot on | same |
| Response | `invalid_pose_indices` | `int32[]` | Which points of `path` are blocked | same |

What counts as blocked: [planner_server](nav2/planner_server.md#services).

## Topic `speed_limit` — `SpeedLimit`

| Field | Type | Default | Meaning | In Nav2 |
|---|---|---|---|---|
| `header` | `Header` | — | Time and frame | same |
| `percentage` | `bool` | `false` | `true`: `speed_limit` is a percentage | same |
| `speed_limit` | `double` | 0 | m/s or %; 0 = no limit | same |

The costmap's `speed_filter` always sends m/s. A percentage scales the velocity the plugin computed, not the maximum speed.

The map services (`LoadMap`, `SaveMap`, …) are in [srf-map](https://github.com/dooboostore-robotics/srf-map).
