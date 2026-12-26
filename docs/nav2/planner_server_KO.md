[English](planner_server.md) · 한국어

# planner_server — 전체 경로 계획

> **요약**: `compute_path_to_pose` 액션을 맡는다. planner 플러그인(Navfn, Theta\*, Smac)으로 global costmap 위에 경로를 만들고, `plan` 토픽(latched)에도 낸다.

## 언제 쓰나

- 지도 위의 두 점 사이에 **벽을 피하는 경로**가 필요할 때 (bt_navigator가 부른다).
- 달리지 않고 **경로를 미리 보고** 싶을 때 (`compute_path_through_poses`로 경유점 미리보기).
- 계획 방법을 여럿 불러 두고 **목표마다 고르고** 싶을 때 (`planner_id`).

## 그림

```mermaid
flowchart TD
  A["목표를 받음<br/>(goal, start, use_start, planner_id)"] --> B{"planner_id가<br/>planners_에 있나?<br/>(비었으면 = 이름순 첫째)"}
  B -- 아니오 --> E1["INVALID_PLANNER"]
  B -- 예 --> C{"global_costmap에<br/>지도가 있나?"}
  C -- 아니오 --> E2["UNKNOWN<br/>'지도가 아직 없다'"]
  C -- 예 --> D{"use_start?"}
  D -- 예 --> S1["start를 costmap 프레임으로 (TF)"]
  D -- 아니오 --> S2["로봇 자세 = costmap.get_robot_pose()"]
  S1 & S2 --> G["goal을 costmap 프레임으로 (TF)"]
  G -- 실패 --> E3["TF_ERROR"]
  G --> P["plugin.create_plan_3d(costmap, start, goal)"]
  P -- "PlannerError" --> E4["플러그인의 코드<br/>(START_OCCUPIED, NO_VALID_PATH …)"]
  P --> Q["점 목록 → Path<br/>마지막 점 = 목표 좌표<br/>점마다의 yaw = 다음 점 쪽<br/>마지막 두 점의 yaw = 목표 yaw"]
  Q --> R["결과 + plan 토픽 (latched)"]
```

## 동작

1. **플러그인 준비 (생성자)**: `planner_plugins`의 id마다 `<id>.plugin`을 읽어 등록부에서 만들고 `configure(*this, id)`를 부른다. 플러그인은 이 노드에 자기 `<id>.*` 파라미터를 선언한다. `<id>.plugin`이 등록부에 없으면 파라미터 검사가 실패한다.
2. **프레임 옮기기**: 시작이나 목표가 costmap 프레임(`global_costmap`의 `global_frame`, 보통 `map`)이 아니면 TF로 옮긴다(x, y, yaw와 프레임의 z 차이). 빈 프레임은 같은 프레임으로 본다. `use_start`가 없으면 시작 높이는 로봇 TF의 z다.
3. **계획**: 플러그인이 `(x, y, z)` 점 목록을 돌려준다. `plan_3d=true`이고 costmap에 높이 층이 있으면 Navfn, Theta\*, Smac 2D가 3D로 찾는다. 아니면(다른 플러그인, 2D costmap, `plan_3d=false`) 2D 경로에 시작 z에서 목표 z까지 거리에 비례하는 비탈을 넣는다. 바퀴 로봇에는 `plan_3d=false`를 쓴다: 3D 찾기는 2D 지도에만 있는 벽을 보지 못한다. `keep_altitude=true`면 z = 0인 목표를 "높이 없음"으로 보고 시작 높이를 쓴다. 목록이 비었으면 목표점 하나만 넣는다.
4. **Path 만들기**: 마지막 점은 **목표 좌표로 바꾸고**, 점마다의 방향은 다음 점을 보게 하고, 마지막 두 점은 목표 yaw를 갖게 한다(위아래로 곧은 3D 구간은 앞의 yaw를 지킨다). controller의 도착 방향 확인이 경로 끝의 yaw를 쓰기 때문이다.
5. **내기**: 성공하면 결과와 함께 `plan`을 latched로 낸다. `planning_time`에는 걸린 초가 들어간다.
6. **through_poses**: 경유점마다 위를 되풀이해 경로를 이어 붙인다. 첫 구간은 `use_start`면 `start`에서, 아니면 로봇 자세에서 시작하고, 다음 구간들은 앞 경유점에서 시작한다.

## 인터페이스

### 액션 (서버)

| 이름 | 타입 | 설명 |
|---|---|---|
| `compute_path_to_pose` | `nav2_msgs/ComputePathToPose` | goal: `goal`, `start`, `use_start`, `planner_id` → 결과: `path`, `planning_time`, `error_code`, `error_msg` |
| `compute_path_through_poses` | `nav2_msgs/ComputePathThroughPoses` | goal: `goals[]`, `start`, `use_start`, `planner_id` |

오류 코드 (`ComputePathToPoseResult`): `NONE`=0, `UNKNOWN`=200, `INVALID_PLANNER`=201, `TF_ERROR`=202, `START_OUTSIDE_MAP`=203, `GOAL_OUTSIDE_MAP`=204, `START_OCCUPIED`=205, `GOAL_OCCUPIED`=206, `TIMEOUT`=207, `NO_VALID_PATH`=208. 실패해도 액션 상태는 `Succeeded`이므로 `error_code`를 확인한다. 아직 지도가 없으면 `error_msg`가 `"global_costmap에 지도가 아직 없다"`다.

### 서비스

| 이름 | 타입 | 설명 |
|---|---|---|
| `is_path_valid` | `nav2_msgs/IsPathValid` | 요청 `path`, `waypoints`(우리 것) → 응답 `is_valid`, `invalid_pose_indices`: 로봇 앞쪽의 경로점 가운데 지금 global costmap에서 막힌(lethal이나 inscribed) 것이 있나? 프로세스 안에서만 |
| `planner_server/list_plugins` | `std_msgs/String` → `std_msgs/String` | JSON `{"current": id, "loaded": [{id, type, description}], "available": [{type, description}]}` |
| `planner_server/set_plugin` | `std_msgs/String` → `std_msgs/String` | 실행 중에 플러그인을 고른다: 불러온 id 나 available 의 type. 안 불러온 type 은 그때 불러온다 (id = 클래스 이름, 파라미터는 `<id>.*`). 다음 계획부터 쓴다 (`navigate_to_pose` 는 달리는 중에도 `replanning_period` 마다 다시 계획한다). 목표가 `planner_id` 를 적었으면 그것이 먼저다. 답: JSON `{"ok": true}` · `{"ok": false, "error": "..."}` |

`is_path_valid`는 로봇에 가장 가까운 경로점부터 마지막 바로 앞 점까지 본다(마지막 점은 부탁받은 목표 그대로라 막혀 있을 수 있다). 로봇이나 요청의 `waypoints` 가운데 하나에서 0.3 m 안에 있는 inscribed 칸은 세지 않는다: 계획도 그런 자리에서 구간을 시작하게 해 준다(벽 옆의 로봇이나 경유점). costmap, 로봇 자세, 경로점이 없으면 `is_valid = true`로 답한다.

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 출력 | `plan` (파라미터) | `nav_msgs/Path` | `QOS_LATCHED` | 성공한 경로 |
| 입력 | `tf`, `tf_static` | | | 프레임 옮기기 |

costmap은 토픽이 아니다. 생성자에 넘긴 `CostmapNode&`에서 바로 읽는다.

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `planner_plugins` | string[] | `["GridBased"]` | 비면 안 됨 | 불러올 planner id 목록 (읽기 전용) |
| `<id>.plugin` | string | `"nav2_navfn_planner::NavfnPlanner"` | 등록부에 있어야 함 | 그 id의 플러그인 이름 (읽기 전용) |
| `<id>.*` | | | | 플러그인 파라미터 → [planners.md](planners_KO.md) |
| `plan_topic` | string | `"plan"` | | 경로 토픽 |
| `plan_3d` | bool | `true` | | costmap에 높이 층이 있으면 3D로 찾는다 (실행 중에 바꿀 수 있다) |
| `keep_altitude` | bool | `false` | | 목표 z = 0을 "시작 높이 그대로"로 본다 (실행 중에 바꿀 수 있다) |
| `enable_plan` | bool | `true` | | `plan`을 낸다. 액션 결과의 경로는 이것과 상관없다 |

## 예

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

`planner_ids()`가 불러온 id들을 준다. 내 planner를 끼우려면 [planners.md](planners_KO.md#내-것-만들기)를 본다.

## ROS 2 Nav2와 견주면

- **같은 것**: 액션, `compute_path_to_pose`의 오류 코드, `planner_plugins` + `<id>.plugin` 짜임, 플러그인 이름.
- **다른 것**:
  - costmap을 갖고 있지 않다. 밖에서 만든 `CostmapNode`의 참조를 받는다.
  - `planner_id`가 비었으면 **id 이름순(알파벳)으로 첫 플러그인**을 쓴다 (`planner_plugins`에 적힌 차례가 아니다).
  - 경로의 끝(마지막 점 = 목표, 마지막 두 점의 yaw = 목표 yaw)은 서버가 다룬다.
  - `compute_path_through_poses`도 같은 코드 200–208을 쓴다 (Nav2: 300–309, `NO_VIAPOINTS_GIVEN`이 있다). `goals`가 비면 `NO_VALID_PATH`이고 빈 `plan`을 내서 미리보기 경로를 지운다 (뷰어의 취소 버튼이 이것을 보낸다).
  - 경로에 z가 있다. 진짜 3D 찾기에는 `voxel_layer`의 높이 층이 필요하다 ([planners.md](planners_KO.md#3d-계획)).

## 주의할 점과 한계

- 목표 칸이 막혀 있으면 플러그인이 `tolerance` 안의 가까운 빈 칸으로 목표를 옮겨 찾지만, 서버는 **마지막 점을 원래 목표 좌표로 되돌린다**. 그래서 경로의 끝이 장애물 안에 놓일 수 있다.
- 계획은 액션 자신의 스레드에서 한 번에 요청 하나씩 돈다: 두 액션에는 저마다 스레드가 있지만 planner 플러그인 안에는 한 번에 하나만 들어간다. 큰 지도에서 느린 planner(Smac Hybrid 등)를 쓰면 bt_navigator의 다시 계획도 그만큼 늦어진다.
- `keep_altitude=true`면 목표로 z = 0(착륙)을 부탁할 수 없다. `compute_path_through_poses`에서는 다음 구간들이 앞 목표의 자세에서 시작하므로, 2D 경유점(z = 0)은 첫째 다음부터 높이 0으로 계획된다.
- 지도(`map`)를 받기 전에는 모든 요청이 `UNKNOWN`으로 실패한다.

## 관련 문서

- [nav2 개요](README_KO.md) · [planners.md](planners_KO.md) · [costmap.md](costmap_KO.md) · [bt_navigator.md](bt_navigator_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_nav/nodes/planner_server_node.hpp`](../../include/srf_nav/nodes/planner_server_node.hpp)
- [`src/nodes/planner_server_node.cpp`](../../src/nodes/planner_server_node.cpp)
