English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: Two ways to drive, and the nodes around them. The **Nav2-style stack** is five node classes that talk through actions and share two costmaps by C++ reference; **`navigator`** does the same job in one node, without the lidar. Behind either one, `velocity_smoother` and `collision_monitor` check every velocity command. Topics and a goal step by step are in the [nav2 overview](nav2/README.md).

## Parts

```mermaid
flowchart LR
    FE["frontier_explorer"] -- "navigate_to_pose" --> BT
    subgraph S["Nav2-style stack"]
        BT["bt_navigator"] --> PS["planner_server"]
        BT --> CS["controller_server"]
        BT --> BS["behavior_server"]
        GC["global costmap"] -. "read directly" .-> PS
        LC["local costmap"] -. "read directly" .-> CS
        LC -. "optional" .-> BS
    end
    N["navigator<br/>(instead of the stack)"]
    CS & BS & N -- "cmd_vel_nav" --> V["twist_mux (srf-mux)<br/>velocity_smoother<br/>collision_monitor"] -- "cmd_vel" --> W["wheels"]
```

| Part | Code | What it does |
|---|---|---|
| `bt_navigator` | `nodes/bt_navigator_node` | Conducts a goal: plan, follow, replan, recover. The order is C++ code, not a behavior tree file |
| `planner_server` | `nodes/planner_server_node`, `planners/` | Path on the global costmap, by a planner plugin |
| `controller_server` | `nodes/controller_server_node`, `controllers/` | Velocity on the local costmap, by a controller plugin; decides "arrived" and "stuck" |
| `behavior_server` | `nodes/behavior_server_node` | `spin`, `backup`, `wait` |
| costmaps | `nodes/costmap_node`, `costmap/` | Map, sensors, zones and inflation as one cost grid; the same class twice |
| `navigator` | `nodes/navigator_node` | A\* and path following in one node, on the map only |
| `velocity_smoother` | `nodes/velocity_smoother_node` | Speed and acceleration limits |
| `collision_monitor` | `nodes/collision_monitor_node` | Last check against the lidar |
| `frontier_explorer` | `nodes/frontier_explorer_node` | Sends goals to the edge of the known map |
| codecs | `codecs` | Wire format of the actions that go between apps ([messages](messages.md)) |
| viewer panels | `viz/` | `core/` is shared by the Qt, web and terminal panels |

Plugins are looked up by name in a registry (`builtin_planners()`, `builtin_controllers()`) that is passed to the server; nothing is loaded from a `.so`.

## Threads

Subscriptions and timers of one node run one after another, on the executor of srf-engine. An action runs on a thread of its own server, one goal at a time:

| Node | Action threads | Note |
|---|---|---|
| `bt_navigator` | 2 | A mutex lets only one of the two goals run |
| `planner_server` | 2 | One per action |
| `controller_server` | 1 | Computes the velocity. The timer (`controller_frequency`) only wakes it up |
| `behavior_server` | 3 | One per behavior |
| `frontier_explorer` | 1 | The whole exploration is one goal |
| `navigator`, `velocity_smoother`, `collision_monitor`, costmaps | 0 | Timers and subscriptions only |

- Each rebuild of a costmap makes a new grid and swaps the pointer, so the grid that `costmap()` returned stays as it is.
- The servers hold a reference to the costmap node. Create the costmaps first and destroy them last.
- A service (`is_path_valid`, `list_plugins`) called inside the process runs on the thread of the caller.

## Flow

The normal order is in the [nav2 overview](nav2/README.md#one-navigate_to_pose-step-by-step). This is what happens when it does not go straight through (`navigate_to_pose`):

```mermaid
sequenceDiagram
    participant C as client
    participant BT as bt_navigator
    participant CS as controller_server
    participant BS as behavior_server
    C->>BT: goal 1
    BT->>CS: follow_path
    alt no velocity is free of collision
        CS-->>BT: NO_VALID_CONTROL, cmd_vel 0
        BT->>BS: spin, backup, wait
        BT->>CS: new path, follow_path
    else recoveries used up
        BT-->>C: the error_code of the controller
    else a new goal comes in
        C->>BT: goal 2
        BT-->>C: goal 1 ends with NONE,<br/>"새 경로로 바뀌었다"
        BT->>CS: follow_path for goal 2
        Note over CS: takes over while driving, no stop
    else cancel
        C->>BT: cancel
        BT->>CS: cancel
        Note over CS: cmd_vel 0
        BT-->>C: Canceled
    end
```

A failed goal still ends with action status `Succeeded`: read `error_code` ([bt_navigator](nav2/bt_navigator.md#actions-server)).

## States

One `follow_path` goal in `controller_server`:

```mermaid
stateDiagram-v2
    [*] --> Waiting: goal
    Waiting --> Following: costmap and robot pose are there
    Waiting --> Failed: startup_wait is over
    Following --> Standing: NO_VALID_CONTROL,<br/>failure_tolerance is not 0
    Standing --> Following: a velocity is found
    Standing --> Failed: failure_tolerance is over
    Following --> Turning: position reached
    Turning --> Arrived: heading reached
    Following --> Failed: plugin error or no progress
    Turning --> Failed: no progress
    Arrived --> [*]
    Failed --> [*]
```

A cancel or a newer path ends the goal from any state. A cancel and a failure send `cmd_vel` 0; a newer path does not, because the robot goes on driving. The states of the whole goal are in [bt_navigator](nav2/bt_navigator.md#flow-diagram), those of the light node in [navigator](navigator.md#flow-diagram).

## Messages

The action, service and topic types are in `srf_nav/msgs.hpp`: [messages](messages.md).
