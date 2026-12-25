[English](navigator.md) · 한국어

# navigator — 가벼운 내비게이션 (A* 경로 + 경로 따라가기)

> **요약**: `goal_pose`(목표 하나)나 `goal_poses`(목표 여럿)를 받아 `map` 위에 **A\*로 경로**를 만들고, 앞쪽의 한 점(lookahead)을 향해 방향을 잡으며 따라간다. 나온 속도는 `cmd_vel_nav`에 낸다. nav2(planner + controller + BT)를 노드 하나에 줄여 담은 작은 판이다.

## 언제 쓰나

- 작은 로봇이나 데모가 **지도 위의 한 점으로 가야** 하는데 nav2 전체([nav2 노드들](nav2/README_KO.md))는 너무 무거울 때.
- 뷰어의 "목표 정하기", "경유점 여럿", "미리보기"를 바로 쓰고 싶을 때.
- 움직이는 장애물 피하기, 복구 동작, behavior tree가 필요하면 nav2를 쓴다.

## 그림

```mermaid
flowchart LR
    M["map (latched)"] --> N[navigator]
    G["goal_pose<br/>(PoseStamped)"] --> N
    GS["goal_poses<br/>(Path)"] --> N
    P["preview_goal · preview_goals"] --> N
    C["cancel_goal (Empty)"] --> N
    TF["tf: map → base_footprint"] --> N
    N -- "cmd_vel_nav" --> MUX[twist_mux]
    N -- "plan (latched)" --> V[뷰어]
    N -- "goal_status (latched)" --> V
    N -- "global_costmap/costmap<br/>local_costmap/costmap (latched)" --> V
```

상태 (`goal_status` 글):

```mermaid
stateDiagram-v2
    state "지도 준비됨" as map_ready
    state "따라감" as following
    state "미리보기" as preview
    state "방향 맞춤" as aligning
    state "경유점 도착" as waypoint_reached
    state "도착" as reached
    state "취소됨" as canceled
    [*] --> map_ready: 지도를 받음 ("map ready")
    map_ready --> following: goal_pose / goal_poses
    map_ready --> preview: preview_goal(s) — 경로만 그린다
    following --> aligning: 목표의 xy_tolerance 안, 방향이 다름 ("aligning waypoint")
    aligning --> waypoint_reached: 중간 목표의 방향이 맞음 → 다음 구간
    waypoint_reached --> following
    aligning --> reached: 마지막 목표의 방향이 맞음 (멈춤)
    following --> canceled: cancel_goal
    following --> map_ready: 새 지도 (경로를 버린다)
    reached --> following: 새 목표
```

## 동작

### 1. 지도 → 비용 격자

`map`이 올 때마다 가고 있던 목표를 버리고 격자를 다시 만든다.

| 지도의 값 | 비용 |
|---|---|
| −1 (모름) | 255 — **지나갈 수 없다** (지도에서 아는 곳으로만 다닌다) |
| ≥ 50 (벽) | 254 — 지나갈 수 없다 |
| 벽에서 `inflation` m 안 | 거리에 따라 99 (벽 바로 옆) → 1 (가장자리) |
| 나머지 | 0 |

크기가 0인 지도(map_server `unload_map`)면 "map unloaded", 모양이 잘못된 지도면 "map invalid"를 알리고 멈춤 명령(0)을 낸다.

### 2. A* 경로

- 시작 = TF `map_frame → robot_frame`, 목표 = 메시지의 자세 (`frame_id`가 비었거나 `map_frame`이 아니면 TF로 옮긴다).
- 시작이나 목표 칸이 막혀 있으면 반지름 24칸 안의 가장 가까운 빈 칸으로 옮긴다.
- 8방향으로 움직인다(옆 칸이 하나라도 막혀 있으면 대각선 금지 — 모서리를 질러 가지 않는다). 칸 비용은 `움직인 거리 + 0.01 × 부풀린 값`이라 벽에서 조금 떨어진 길을 고른다.
- `goal_poses`는 이어지는 목표 사이마다 계획해 경로 하나로 붙인다. 한 구간이라도 실패하면 요청 전체를 거절한다. 옮길 수 없는 목표는 건너뛴다.
- 계획은 `plan`(latched)에 낸다. `preview_*`는 계획해서 내기만 하고 로봇은 움직이지 않는다. 미리보기는 가고 있던 목표를 대신하므로, 로봇이 달리고 있으면 먼저 취소한다.

### 3. 따라가기 (`controller_frequency` Hz)

1. 지금 구간의 끝까지 거리가 `xy_tolerance` 안이면:
   - 방향 차이가 `yaw_tolerance` 안 → 중간 목표면 다음 구간("waypoint reached"), 마지막 목표면 멈춤("reached").
   - 아니면 제자리에서 돈다, `w = clamp(1.5 × 오차, ±wz_max)` ("aligning waypoint").
2. 아니면 가장 가까운 점부터 앞으로 가며 로봇에서 `lookahead` m 이상 떨어진 첫 경로점을 겨누고, 그쪽과의 방향 차이 `e`로:
   - `|e| > 1.2 rad` → 제자리에서 돈다, `w = clamp(1.8e, ±wz_max)`
   - 아니면 → `v = vx_max × max(0.25, 1 − |e|/1.6)`, `w = clamp(1.8e, ±wz_max)`
3. `costmap_period`마다 `local_costmap/costmap`(전체 격자에서 잘라낸, 로봇 둘레 한 변 `local_costmap_size` m의 정사각형)을 낸다.

`cancel_goal`이 오면 멈춤 명령과 빈 `plan`을 내고 상태가 "canceled"가 된다.

## 인터페이스

### 토픽

| 방향 | 기본 이름 (파라미터) | 타입 | QoS |
|---|---|---|---|
| 입력 | `map` (`map_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |
| 입력 | `goal_pose` (`goal_topic`) | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` |
| 입력 | `goal_poses` (`goals_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` |
| 입력 | `preview_goal` (`preview_goal_topic`) | `geometry_msgs/PoseStamped` | `QOS_DEFAULT` |
| 입력 | `preview_goals` (`preview_goals_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` |
| 입력 | `cancel_goal` (`cancel_topic`) | `std_msgs/Empty` | `QOS_DEFAULT` |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` |
| 출력 | `cmd_vel_nav` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` |
| 출력 | `plan` (`plan_topic`) | `nav_msgs/Path` | `QOS_LATCHED` |
| 출력 | `goal_status` (`status_topic`) | `std_msgs/String` | `QOS_LATCHED` (바뀔 때만) |
| 출력 | `global_costmap/costmap` (`global_costmap_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |
| 출력 | `local_costmap/costmap` (`local_costmap_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` |

빈 `goal_poses`(자세 0개)는 목표를 지우고 멈춘다("no goals").

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `map_topic`과 다른 토픽 이름 10개 | string | 위 표 참고 | | 구독하는 여섯(`map_topic`, `goal_topic`, `goals_topic`, `preview_goal_topic`, `preview_goals_topic`, `cancel_topic`)은 읽기 전용이다. 내는 것들은 낼 때마다 읽는다 |
| `map_frame` | string | `"map"` | | |
| `robot_frame` | string | `"base_footprint"` | | |
| `controller_frequency` | double | `20.0` | > 0 | 제어 주기 (Hz. 바꾸면 타이머를 다시 만든다) |
| `vx_max` | double | `0.20` | > 0 | 최대 선속도 (m/s) |
| `wz_max` | double | `1.0` | > 0 | 최대 각속도 (rad/s) |
| `lookahead` | double | `0.35` | > 0 | 겨누는 점까지의 거리 (m) |
| `inflation` | double | `0.24` | > 0 | 벽을 부풀리는 반지름 (m. 바꾸면 마지막 지도로 격자를 다시 만든다) |
| `xy_tolerance` | double | `0.20` | > 0 | 도착으로 치는 거리 (m) |
| `yaw_tolerance` | double | `0.35` | > 0 | 도착으로 치는 방향 차이 (rad) |
| `local_costmap_size` | double | `4.0` | > 0 | local costmap 한 변의 길이 (m) |
| `costmap_period` | double | `0.5` | > 0 | local costmap을 내는 주기 (s) |
| `enable_plan` · `enable_goal_status` · `enable_cmd_vel` · `enable_global_costmap` · `enable_local_costmap` | bool | `true` | | 그 토픽을 낸다 |

## 예

```cpp
#include "srf_nav/nodes/navigator_node.hpp"

nodes.push_back(std::make_unique<srf_nav::NavigatorNode>(
    context, "navigator",
    std::map<std::string, srf_engine::ParamValue>{{"vx_max", 0.3}, {"inflation", 0.3}}));

// Send a goal from another node
srf_engine::msgs::PoseStamped goal;
goal.header.frame_id = "map";
goal.pose.position = {2.0, 1.0, 0.0};
goal.pose.orientation = srf_engine::math::from_yaw(1.57);
srf_engine::Node my_node(context, "my_node");
my_node.publish("goal_pose", goal);
```

상태: `navigator.active()`, `path_size()`.

## ROS 2와 다른 점

- nav2는 planner_server, controller_server, bt_navigator, behavior_server로 나뉘고 액션(`navigate_to_pose`)으로 이어진다. 이 노드는 목표를 **토픽으로만** 받고 결과를 `goal_status` 글로 알린다(액션이 아니다). 액션이 필요하면 [nav2](nav2/README_KO.md)를 쓴다.
- **지도에 있는 장애물만** 피한다(라이다를 보지 않는다). 그때그때 나타나는 장애물은 [collision_monitor](collision_monitor_KO.md)가 맡는다.
- 헤더의 주석에는 "pure pursuit"라고 적혀 있지만 실제 제어는 곡률 계산이 아니다. **겨눈 점과의 방향 차이에 비례하는 각속도**에, 그 차이만큼 줄인 선속도를 더한 것이다.

## 주의할 점과 한계

- 모르는 칸(−1)은 지나갈 수 없으므로 SLAM 중에는 아직 보지 못한 곳으로 계획하지 않는다.
- 새 지도가 오면(지도를 만드는 중에는 매초 올 수도 있다) **가고 있던 목표가 취소된다**. 지도를 만들며 달리려면 [frontier_explorer](frontier_explorer_KO.md) + nav2를 쓴다.
- 자세(`map → base_footprint` TF)가 없으면 "no map pose (2D Pose Estimate first)"로 목표를 거절한다.
- 뒤로는 절대 가지 않는다.

## 관련 문서

- [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md) — `cmd_vel_nav`(우선순위 10)를 사람의 조종과 섞는다
- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) · [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md) — 지도와 자세
- [nav2](nav2/README_KO.md) — 내비게이션 전체 묶음

## 소스 위치

- [`include/srf_nav/nodes/navigator_node.hpp`](../include/srf_nav/nodes/navigator_node.hpp)
- [`src/nodes/navigator_node.cpp`](../src/nodes/navigator_node.cpp)
