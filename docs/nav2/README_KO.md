[English](README.md) · 한국어

# nav2 — 스스로 주행하는 묶음

> **요약**: 지도 위의 목표 자세 하나(`navigate_to_pose`)를 주면 **경로를 계획하고(planner), 속도를 내며 따라가고(controller), 막히면 복구하는(behavior)** 노드들의 묶음이다. 액션 이름, 메시지, 플러그인 이름은 ROS 2 Nav2와 같다.

## 언제 쓰나

- 로봇이 **지도 위의 좌표로 스스로 가야** 할 때 ("충전기로 가", "A → B → C로").
- **경로 계획 방법**(Navfn / Theta\* / Smac)이나 따라가기 방법(Pure Pursuit / DWB / MPPI)을 **고르거나, 내 것으로 바꾸고** 싶을 때.
- 지도에 **금지 구역(keepout)** 과 **천천히 가는 구역(speed)** 을 그려 주행이 지키게 하고 싶을 때.

> 더 간단한 것: A\*와 경로 따라가기를 노드 하나에 담은 `srf_nav::NavigatorNode` ([navigator.md](../navigator_KO.md)). 플러그인, 복구, costmap이 필요 없으면 이쪽이 가볍다.

## 한눈에 보는 부품

| 노드 (클래스) | 하는 일 | 문서 |
|---|---|---|
| `BtNavigatorNode` | `navigate_to_pose` / `navigate_through_poses`를 받아 **계획 → 따라가기 → (실패하면) 복구 → 다시 계획**의 흐름을 지휘한다 | [bt_navigator.md](bt_navigator_KO.md) |
| `PlannerServerNode` | `compute_path_to_pose` — global costmap 위에 **경로(Path)** 를 만든다 | [planner_server.md](planner_server_KO.md) |
| `ControllerServerNode` | `follow_path` — local costmap을 보며 **돌 때마다 속도(cmd_vel)** 를 낸다 | [controller_server.md](controller_server_KO.md) |
| `BehaviorServerNode` | `spin` · `backup` · `wait` — 제자리 돌기, 뒤로 가기, 기다리기 | [behavior_server.md](behavior_server_KO.md) |
| `CostmapNode` | 지도, 레이저, 지도 마커 구역을 겹쳐 **칸마다의 비용(0~255)** 으로 만든다 (global과 local, 둘을 만든다) | [costmap.md](costmap_KO.md) |
| 지역 controller 플러그인 | Regulated Pure Pursuit · DWB · MPPI · Rotation Shim | [controllers.md](controllers_KO.md) |
| 전역 planner 플러그인 | Navfn · Theta\* · Smac 2D · Smac Hybrid | [planners.md](planners_KO.md) |

## 데이터 흐름

실제 앱(`recycling-ws` 엔진, srf-examples)의 구성이다. nav2 노드들은 **`cmd_vel_nav`** 에 속도를 내고, 그 뒤의 `twist_mux` → `velocity_smoother` → `collision_monitor`가 사람의 조종과 섞고, 부드럽게 하고, 충돌을 막은 뒤 마지막 `cmd_vel`을 바퀴 controller로 보낸다.

```mermaid
flowchart LR
  subgraph IN["입력"]
    MAP[["map<br/>(OccupancyGrid, latch)"]]
    SCAN[["scan<br/>(LaserScan)"]]
    MK[["map_markers<br/>(MapMarkers, latch)"]]
    TF[["TF<br/>map→odom→base_footprint"]]
    ODOM[["odom<br/>(Odometry)"]]
  end

  subgraph NAV2["nav2"]
    GC["global_costmap<br/>CostmapNode<br/>frame=map"]
    LC["local_costmap<br/>CostmapNode<br/>frame=odom, rolling"]
    PS["planner_server"]
    CS["controller_server"]
    BS["behavior_server"]
    BT["bt_navigator"]
  end

  MAP --> GC
  MK --> GC
  MK --> LC
  SCAN --> LC
  TF --> GC & LC & BT
  ODOM --> CS & BS

  GC -. "costmap()을 바로 읽는다" .-> PS
  LC -. "costmap()을 바로 읽는다" .-> CS
  GC -- "speed_limit<br/>(SpeedLimit, latch)" --> CS

  BT -- "compute_path_to_pose" --> PS
  BT -- "follow_path" --> CS
  BT -- "spin / backup / wait" --> BS

  PS -- "plan (Path, latch)" --> VIZ[뷰어]
  CS -- "local_plan (Path)" --> VIZ
  BT -- "goal_status (String, latch)" --> VIZ

  CS -- "cmd_vel_nav" --> MUX
  BS -- "cmd_vel_nav" --> MUX
  TELEOP["teleop"] -- "cmd_vel_teleop" --> MUX
  MUX["twist_mux"] -- "cmd_vel_mux" --> SM["velocity_smoother"]
  SM -- "cmd_vel_smoothed" --> CM["collision_monitor"]
  CM -- "cmd_vel" --> DD["diff_drive_controller<br/>(control)"]
  DD -- "odom" --> ODOM
```

- 점선은 토픽이 아니라 **C++ 참조로 바로 읽는 것**이다. `PlannerServerNode`와 `ControllerServerNode`는 생성자에서 `CostmapNode&`를 받아 `costmap()`을 바로 읽는다(costmap을 토픽으로 복사하지 않는다).
- `twist_mux`, `velocity_smoother`, `collision_monitor`는 nav2 밖의 보통 노드다 ([velocity_smoother.md](../velocity_smoother_KO.md) · [collision_monitor.md](../collision_monitor_KO.md). [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md)는 srf-mux에 있다). `diff_drive_controller`는 [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md#내장-controller-builtin_controllers) 문서를 본다.
- 기본값은 `controller_server`의 `cmd_vel_topic`이 `cmd_vel`, `behavior_server`의 것이 `cmd_vel_nav`이다. 위처럼 mux를 쓰면 둘 다 `cmd_vel_nav`로 둔다.

## navigate_to_pose 하나가 가는 차례

```mermaid
sequenceDiagram
  autonumber
  participant C as 부르는 쪽
  participant BT as bt_navigator
  participant PS as planner_server
  participant CS as controller_server
  participant BS as behavior_server

  C->>BT: navigate_to_pose (목표)
  BT->>PS: compute_path_to_pose (시작 = 로봇 TF)
  PS-->>BT: 경로 (+ plan 토픽, latched)
  BT->>CS: follow_path (경로)
  Note over BT: goal_status = "following"
  loop 10 ms마다
    CS-->>BT: (가는 중)
    BT-->>C: feedback (남은 직선 거리 · 흐른 시간 · 복구 횟수)
    alt replanning_period (기본 1초)가 지났다
      BT->>PS: compute_path_to_pose
      PS-->>BT: 새 경로
      BT->>CS: follow_path (새 경로) — 앞의 목표는 "새 경로로 바뀌었다"로 끝난다
    end
  end
  alt 도착했다
    CS-->>BT: error_code = NONE
    BT-->>C: 결과 NONE, goal_status = "reached"
  else 따라가지 못했다 (복구가 남았다)
    CS-->>BT: error_code ≠ NONE
    BT->>BS: spin (π)
    BT->>BS: backup (0.5 m, 0.1 m/s)  — recovery_backup=true일 때
    BT->>BS: wait (1초)
    BT->>PS: 바로 다시 계획 → follow_path
  else 복구를 다 썼다
    BT-->>C: 결과 = controller의 error_code, goal_status = "failed"
  end
```

("새 경로로 바뀌었다"는 controller가 새 목표에 자리를 내줄 때 돌려주는 `error_msg`다.)

## 3D (높이가 있는 로봇)

모두 켜야 쓰는 것이다. 바닥을 다니는 로봇은 기본값이면 예전과 똑같이 움직인다.

| 어디 | 설정 |
|---|---|
| [costmap](costmap_KO.md#voxel_layer) (global과 local) | `voxel_layer`를 더하고 `z_voxels`, `z_resolution`, `origin_z`, `min/max_obstacle_height`, `point_cloud_sources`를 정한다 |
| [planner_server](planner_server_KO.md) | `plan_3d` (기본 켬), 2D 목표에는 `keep_altitude=true` |
| [controller_server](controller_server_KO.md) | 경로의 높이를 따라가려면 `max_vel_z > 0` |
| [controllers](controllers_KO.md) | 옆으로 가는 `linear.y`: DWB `max_vel_y`, MPPI `motion_model=Omni` |
| [velocity_smoother](../velocity_smoother_KO.md) · [collision_monitor](../collision_monitor_KO.md) | `linear.y` / `linear.z`를 지나가게 한다 |

복구 동작과 `navigate_through_poses`는 여전히 바닥을 다니는 로봇용이다.

## 액션과 토픽 이름

모든 액션 이름은 **노드 이름을 앞에 붙이지 않는 전역 이름**이다(`Context` 하나에 nav2 묶음 하나).

| 이름 | 종류 | 서버 | 메시지 |
|---|---|---|---|
| `navigate_to_pose` | 액션 | bt_navigator | `nav2_msgs/NavigateToPose` |
| `navigate_through_poses` | 액션 | bt_navigator | `nav2_msgs/NavigateThroughPoses` |
| `compute_path_to_pose` | 액션 | planner_server | `nav2_msgs/ComputePathToPose` |
| `compute_path_through_poses` | 액션 | planner_server | `nav2_msgs/ComputePathThroughPoses` |
| `follow_path` | 액션 | controller_server | `nav2_msgs/FollowPath` |
| `spin` · `backup` · `wait` | 액션 | behavior_server | `nav2_msgs/Spin` · `BackUp` · `Wait` |
| `is_path_valid` | 서비스 (프로세스 안) | planner_server | `nav2_msgs/IsPathValid` |
| `planner_server/list_plugins` · `controller_server/list_plugins` | 서비스 | 그 이름의 노드 | `std_msgs/String` → `std_msgs/String`에 담은 JSON |
| `planner_server/set_plugin` · `controller_server/set_plugin` | 서비스 | 그 이름의 노드 | `std_msgs/String` (id · type) → `std_msgs/String` 에 JSON. 실행 중에 바꾼다 |
| `plan` | 토픽 (latch) | planner_server, bt_navigator | `nav_msgs/Path` |
| `local_plan` | 토픽 | controller_server | `nav_msgs/Path` |
| `<costmap_name>/costmap` | 토픽 (latch) | CostmapNode | `nav_msgs/OccupancyGrid` |
| `<costmap_name>/costmap_voxels` | 토픽 (latch) | CostmapNode (`voxel_layer`) | `sensor_msgs/PointCloud2` |
| `speed_limit` | 토픽 (latch) | CostmapNode (`speed_filter`) | `nav2_msgs/SpeedLimit` |
| `goal_status` | 토픽 (latch) | bt_navigator | `std_msgs/String` |

액션은 안에서 `<action>/send_goal`과 `<action>/cancel_goal` 서비스, `<action>/_action/event` 토픽으로 움직인다. 서버마다 목표를 **한 번에 하나씩, 온 차례대로** 돌린다.

## 예 (전체 묶음)

```cpp
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

using srf_engine::ParamValue;

auto global = std::make_unique<srf_nav::CostmapNode>(
    context, "global_costmap",
    std::map<std::string, ParamValue>{
        {"global_frame", std::string("map")},
        {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
        {"robot_radius", 0.22},
        {"inflation_radius", 0.55}});
auto local = std::make_unique<srf_nav::CostmapNode>(
    context, "local_costmap",
    std::map<std::string, ParamValue>{
        {"global_frame", std::string("odom")},
        {"plugins", std::vector<std::string>{"obstacle_layer", "keepout_filter", "inflation_layer"}},
        {"rolling_window", true}, {"width", 3.0}, {"height", 3.0},
        {"robot_radius", 0.22}, {"inflation_radius", 0.35}});

// Costmaps are passed by reference → create them before planner/controller, and keep them alive longer.
auto planner = std::make_unique<srf_nav::PlannerServerNode>(
    context, *global, "planner_server",
    std::map<std::string, ParamValue>{{"planner_plugins", std::vector<std::string>{"GridBased"}}});
auto controller = std::make_unique<srf_nav::ControllerServerNode>(
    context, *local, "controller_server",
    std::map<std::string, ParamValue>{
        {"controller_plugins", std::vector<std::string>{"FollowPath"}},
        {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
        {"cmd_vel_topic", std::string("cmd_vel_nav")}});
auto behavior = std::make_unique<srf_nav::BehaviorServerNode>(context);   // cmd_vel_nav is the default
auto bt = std::make_unique<srf_nav::BtNavigatorNode>(context);
```

목표 보내기:

```cpp
#include "srf_engine/action/action_client.hpp"
#include "srf_nav/msgs.hpp"

srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                  srf_nav::NavigateToPoseResult>
    client(context, srf_nav::NAVIGATE_TO_POSE_ACTION);
srf_nav::NavigateToPoseGoal goal;
goal.pose.header.frame_id = "map";
goal.pose.pose.position = {2.0, 1.0, 0.0};
goal.pose.pose.orientation.w = 1.0;
auto handle = client.send_goal(goal);
auto result = handle->result(60.0);   // ActionResult (status + std::any result)
```

## 플러그인 고르기

pluginlib 대신 **이름 → 만드는 함수의 정적 등록부**([srf-engine 플러그인](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins_KO.md))로 플러그인을 고른다. 파라미터에는 Nav2와 같은 글을 넣는다.

```mermaid
flowchart LR
  P["controller_plugins = [FollowPath]<br/>FollowPath.plugin = '...RegulatedPurePursuitController'"] --> R{"ControllerRegistry<br/>(builtin_controllers())"}
  R -- "create(name)" --> I["RegulatedPurePursuitController"]
  I -- "configure(*this, 'FollowPath')" --> N["파라미터 'FollowPath.*' 선언"]
```

내 플러그인을 쓰려면 등록부에 `add`하고, 그 등록부를 서버 생성자의 마지막 인자로 넘긴다.

```cpp
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"

// MyController: see controllers.md, "Writing your own"
srf_nav::ControllerRegistry registry = srf_nav::builtin_controllers();
registry.add("my_pkg::MyController", [] { return std::make_unique<MyController>(); });
srf_nav::ControllerServerNode controller(context, *local, "controller_server",
    {{"FollowPath.plugin", std::string("my_pkg::MyController")}}, registry);
```

## ROS 2 Nav2와 견주면

| | ROS 2 Nav2 | SRF |
|---|---|---|
| 액션, 메시지, 플러그인 이름 | — | **같다** (`navigate_to_pose`, `nav2_navfn_planner::NavfnPlanner` …) |
| Behavior tree | BehaviorTree.CPP XML을 읽는다 | 기본 BT의 흐름(`navigate_to_pose_w_replanning_and_recovery`)을 **C++ 코드로 고정**했다. `behavior_tree` 필드는 무시한다 |
| 플러그인 불러오기 | pluginlib (.so) | 정적 등록부 (`builtin_*()` + `add`) |
| costmap 함께 쓰기 | 서버마다 자기 costmap 노드를 갖는다 | `CostmapNode`를 따로 만들어 **참조로 넘긴다** |
| Lifecycle | lifecycle 노드 + lifecycle_manager | 만들면 시작, 없애면 멈춤 |
| Footprint | 다각형이나 반지름 | 다각형(`footprint`)이나 반지름. planner는 가운데 칸만 본다 |
| Costmap filter | mask 이미지 + filter info 서버 | **지도 마커 구역**(`map_markers`)을 바로 읽는다 |
| velocity smoother, collision monitor | nav2 패키지 | nav2 밖의 보통 노드 (역할은 같다) |

## 주의할 점과 한계

- 액션 이름이 모두 전역이므로 **`Context` 하나에는 nav2 묶음 하나만** 들어간다.
- `navigate_through_poses`는 복구를 하지 않고, `replan_through_poses=true`일 때만 다시 계획한다 ([bt_navigator.md](bt_navigator_KO.md)).
- 실패해도 액션 상태는 보통 `Succeeded`다. **성공과 실패는 `result.error_code`로 가린다** (취소만 `Canceled`를 준다). 문서마다 있는 결과 표를 본다.

## 관련 문서

- [구조](../architecture_KO.md) (부품, 스레드, 실패와 취소) · [메시지](../messages_KO.md) (모든 필드와 오류 코드)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md) — twist_mux, velocity_smoother, collision_monitor, navigator, map_marker 등
- [control](https://github.com/dooboostore-robotics/srf-control/blob/main/docs/control_KO.md) — `diff_drive_controller` (cmd_vel → 바퀴)
- [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README_KO.md) — 팔 계획 (nav2와 같은 플러그인 짜임)

## 소스 위치

- [`include/srf_nav/`](../../include/srf_nav/) — 헤더 (서버, costmap, controller, planner)
- [`src/`](../../src/) — 구현
- [`include/srf_nav/msgs.hpp`](../../include/srf_nav/msgs.hpp) — 액션 메시지, 오류 코드, 액션 이름 상수
- [`tests/test_nav2.cpp`](../../tests/test_nav2.cpp) — 전체 묶음을 쓰는 예 (주행, 취소)
