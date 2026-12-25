[English](planners.md) · 한국어

# 전역 planner 플러그인 — Navfn, Theta\*, Smac 2D, Smac Hybrid

> **요약**: planner_server가 부르는, "costmap 위에서 시작 → 목표 경로"를 계산하는 넷과, 내 것을 만드는 법.

## 어느 것을 쓰나

| 플러그인 이름 (`<id>.plugin`) | 방법 | 경로 모양 | 이럴 때 |
|---|---|---|---|
| `nav2_navfn_planner::NavfnPlanner` | 8방향 격자 Dijkstra (또는 A\*) | 칸을 따라가는 계단, 45° 꺾임 | **기본.** 가장 단순하고 안정적이다. 차동 구동 |
| `nav2_theta_star_planner::ThetaStarPlanner` | Theta\* (격자 + 곧게 보이면 꼭짓점을 건너뜀) | 몇 개의 **곧은 선** | 넓은 곳에서 짧고 지그재그 없는 경로 |
| `nav2_smac_planner::SmacPlanner2D` | 8방향 A\* + 경로 다듬기 | 부드러운 곡선 | Navfn보다 부드러운 경로, 반복 횟수의 상한이 필요할 때 |
| `nav2_smac_planner::SmacPlannerHybrid` | Hybrid-A\* (위치 + 방향 상태, 호로 움직임) | **최소 회전 반지름을 지키는** 곡선 | 큰 로봇이나 제자리에서 돌 수 없는 로봇. 뒤로 가기도 된다 (Reeds-Shepp) |

```mermaid
flowchart TD
  Q1{"로봇이 제자리에서 돌 수 있나?"} -- 아니오 --> HY["Smac Hybrid"]
  Q1 -- 예 --> Q2{"경로의 모양이 중요한가?"}
  Q2 -- "곧은 선이 좋다" --> TH["Theta*"]
  Q2 -- "곡선이 좋다" --> S2["Smac 2D"]
  Q2 -- "상관없다" --> NF["Navfn"]
```

모든 파라미터는 planner_server 노드에 **`<id>.<이름>`** 으로 선언된다.

## 함께 따르는 동작

```mermaid
flowchart TD
  A["시작, 목표 (costmap 프레임)"] --> B{"시작 칸이 지도 안인가?"}
  B -- 아니오 --> E1["START_OUTSIDE_MAP"]
  B -- 예 --> C{"목표 칸이 지도 안인가?"}
  C -- 아니오 --> E2["GOAL_OUTSIDE_MAP"]
  C -- 예 --> D{"시작 칸 = 254 (벽)인가?"}
  D -- 예 --> E3["START_OCCUPIED"]
  D -- 아니오 --> F{"목표 칸을 지나갈 수 있나?"}
  F -- 아니오 --> G["tolerance 반지름 안의<br/>가장 가까운 빈 칸으로 목표를 옮김"]
  G -- 없음 --> E4["GOAL_OCCUPIED"]
  F -- 예 --> S["찾기"]
  G --> S
  S -- 경로 없음 --> E5["NO_VALID_PATH"]
  S -- 반복 상한 --> E6["TIMEOUT<br/>(Smac, 그리고 모든 3D 찾기)"]
  S --> OK["(x, y) 점 목록"]
```

- **지나갈 수 있는 칸**: 비용 < 253, 또는 `allow_unknown=true`일 때 255(모름).
- **부풀린 띠에서 빠져나오기**: 시작 칸이 253(몸이 벽에 닿는 칸)이면, 시작에서 **0.3 m** 안의 벽 아닌(254가 아닌) 칸을 지나갈 수 있는 것으로 본다.
- 대각선은 옆의 두 칸을 모두 지나갈 수 있을 때만 된다 (모서리를 질러 가지 않는다. Navfn과 Smac 2D).
- 모르는 칸(255)을 지나는 비용은 252로 친다.
- 경로의 방향(yaw)과 마지막 점은 [planner_server](planner_server_KO.md)가 다룬다.

## 3D 계획

planner_server는 `create_plan_3d`를 부른다. costmap에 높이 층이 있고([costmap.md › voxel_layer](costmap_KO.md#voxel_layer)) `plan_3d=true`이면 Navfn, Theta\*, Smac 2D가 저마다의 `tolerance`, `allow_unknown`, 비용 가중치로 복셀을 26방향으로 찾는다(모서리를 질러 가지 않는다):

- Navfn: 한 걸음 = 미터 × (1 + 0.8·비용/50). 어림값은 `use_astar`일 때만.
- Theta\*: 아무 각도나, 가중치 `w_euc_cost` / `w_traversal_cost`.
- Smac 2D: `cost_travel_multiplier`와 `max_iterations`를 쓰는 A\*. 3D에서는 **경로를 다듬지 않는다**.

Navfn과 Theta\*의 3D 찾기는 10,000,000칸 뒤에 `TIMEOUT`으로 멈춘다. Smac 2D는 자기 `max_iterations`를 쓴다. 시작이나 목표가 높이 층 밖이면 `START_OUTSIDE_MAP` / `GOAL_OUTSIDE_MAP`이다. Smac Hybrid와, `create_plan`만 구현한 내 플러그인은 2D 경로에 높이 비탈을 넣은 것을 받는다.

## Navfn

- 움직이는 비용 = 칸 거리(1 또는 √2) × (`50 + 0.8 × 칸 비용`). 벽에 가까운(비용이 큰) 칸을 돌아간다.
- `use_astar=true`면 직선 거리 × 50을 어림값으로 더해 A\*로 더 빨리 찾는다.

| 파라미터 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `tolerance` | double | `0.5` | ≥ 0 | 목표가 막혔을 때 옮겨 볼 반지름 (m) |
| `use_astar` | bool | `false` | | A\* 어림값 |
| `allow_unknown` | bool | `true` | | 모르는 칸을 지나가도 된다 |

## Theta\*

- A\*처럼 칸을 넓혀 가지만, 이웃으로 갈 때 **할아버지 칸에서 그 칸이 곧게 보이면(직선이 닿는 모든 칸을 지나갈 수 있으면)** 부모를 할아버지로 바꿔 꼭짓점을 건너뛴다.
- 구간 비용 = 길이 × (`w_euc_cost` + `w_traversal_cost` × 직선 위의 평균 비용 / 252).
- 결과는 꼭짓점 사이를 칸 크기 간격의 점으로 채운다.

| 파라미터 | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `w_euc_cost` | double | `1.0` | ≥ 0 |
| `w_traversal_cost` | double | `2.0` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `tolerance` | double | `0.5` | ≥ 0 |

## Smac 2D

- 8방향 A\*. 움직이는 비용 = 칸 거리 × (`1 + cost_travel_multiplier` × 칸 비용 / 252), 어림값 = 칸으로 센 직선 거리.
- `max_iterations`를 넘으면 `TIMEOUT`이다.
- `smooth_path=true`면 경로를 다듬는다: 점마다 원래 자리 쪽(`w_data`)과 이웃의 평균 쪽(`w_smooth`)으로 당기기를, 바뀌는 양이 아주 작아질 때까지(많아야 `smoother.max_iterations`번) 되풀이한다. 새 자리의 비용이 253 이상이면 그 점은 옮기지 않는다.

| 파라미터 | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `tolerance` | double | `0.125` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `cost_travel_multiplier` | double | `2.0` | ≥ 0 |
| `max_iterations` | int | `1000000` | > 0 |
| `smooth_path` | bool | `true` | |
| `smoother.w_smooth` | double | `0.3` | ≥ 0 |
| `smoother.w_data` | double | `0.2` | ≥ 0 |
| `smoother.max_iterations` | int | `1000` | > 0 |

## Smac Hybrid

```mermaid
flowchart LR
  S["상태 (칸 i, j, 방향 구간)"] --> M["움직임 3가지 (Reeds-Shepp이면 뒤로 3가지 더)<br/>곧게 · 왼쪽 호 · 오른쪽 호<br/>길이 = √2 × 칸 크기<br/>도는 각 = 길이 / minimum_turning_radius"]
  M --> W["비용 = 길이 × (1 + cost_penalty·칸 비용/252)<br/>× non_straight_penalty (돌 때)<br/>× reverse_penalty (뒤로 갈 때)"]
  W --> H["어림값 = max(직선 거리, 목표에서부터 푼 2D 격자 거리)"]
```

- 방향은 `angle_quantization_bins`개 구간으로 나눈다 (72 → 5°).
- 목표 칸에 닿거나 목표에서 칸 하나 크기 안에 들면 끝난다. **목표의 방향(yaw)은 맞추지 않는다** (도착한 뒤의 방향은 controller_server의 마지막 돌기가 맞춘다).
- `max_iterations`를 넘으면 `TIMEOUT`이다.

| 파라미터 | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `motion_model_for_search` | string | `"DUBIN"` | `DUBIN` (앞으로만) 또는 `REEDS_SHEPP` (뒤로도) |
| `minimum_turning_radius` | double | `0.25` | > 0 (m) |
| `angle_quantization_bins` | int | `72` | > 0 |
| `cost_penalty` | double | `2.0` | ≥ 0 |
| `non_straight_penalty` | double | `1.2` | ≥ 1 |
| `reverse_penalty` | double | `2.0` | ≥ 1 |
| `tolerance` | double | `0.25` | ≥ 0 |
| `allow_unknown` | bool | `true` | |
| `max_iterations` | int | `200000` | > 0 |

## 예

```cpp
#include "srf_nav/nodes/planner_server_node.hpp"

srf_nav::PlannerServerNode planner(
    context, *global, "planner_server",
    {{"planner_plugins", std::vector<std::string>{"GridBased", "Hybrid"}},
     {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")},
     {"GridBased.use_astar", true},
     {"Hybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
     {"Hybrid.motion_model_for_search", std::string("REEDS_SHEPP")},
     {"Hybrid.minimum_turning_radius", 0.4}});
// select with goal.planner_id = "Hybrid" (if empty, the first by name = "GridBased")
```

## 내 것 만들기

```cpp
#include "srf_nav/planners/planner_plugins.hpp"

class StraightLine final : public srf_nav::NavPlannerPlugin {
 public:
  std::vector<std::pair<double, double>> create_plan(const srf_nav::Costmap& costmap,
                                                     const srf_nav::Pose2& start,
                                                     const srf_nav::Pose2& goal) override {
    // on failure, throw PlannerError(ComputePathToPoseResult::NO_VALID_PATH, "...")
    return {{start.x, start.y}, {goal.x, goal.y}};
  }
  std::string type() const override { return "my_pkg::StraightLine"; }
};

auto registry = srf_nav::builtin_planners();
registry.add("my_pkg::StraightLine", [] { return std::make_unique<StraightLine>(); });
// PlannerServerNode(context, global, name, params, registry)
```

planner가 높이 층을 써야 하면 `create_plan_3d`도 재정의한다(`plan_voxels`가 함께 쓰는 복셀 찾기다). 파라미터가 필요하면 `configure(Node& node, const std::string& name)`을 재정의하고 `node.declare_parameter(name + ".x", …)`을 부른다. `global_planner.hpp`에는 도우미 `endpoints`, `make_passable`, `line_clear`(곧게 보이나), `walk_back`, `to_world`, `densify`, `with_altitude`, `line_cells_bresenham`이 있다. `planner_server/list_plugins`에 나올 한 줄은 `description()`을 재정의한다.

## ROS 2 Nav2와 견주면

- **같은 것**: 플러그인 이름, 주요 파라미터의 이름과 기본값, `compute_path_to_pose`의 오류 코드.
- **다른 것**: 모두 **단순하게 다시 만든 것**이다.
  - Navfn은 원본의 potential field 보간과 gradient descent 대신, 격자 Dijkstra/A\*의 칸 경로를 그대로 낸다.
  - Smac 2D의 다듬기는 단순한 되풀이이고, Smac Hybrid에는 analytic expansion, 목표 방향 맞추기, 경로 다듬기가 없다.
  - planner는 footprint로 충돌을 보지 않는다. 로봇 가운데 칸의 비용(부풀리기 포함)만 본다.

## 주의할 점과 한계

- 찾는 상태를 `std::map`에 담으므로 큰 지도에서는 느릴 수 있다. 특히 Hybrid는 방향도 상태라 무겁다(`max_iterations`로 상한을 둔다).
- 플러그인이 막힌 목표를 옮겨도 planner_server가 마지막 점을 원래 목표로 되돌린다 ([planner_server의 주의할 점](planner_server_KO.md#주의할-점과-한계)).

## 관련 문서

- [nav2 개요](README_KO.md) · [planner_server](planner_server_KO.md) · [costmap](costmap_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_nav/planners/`](../../include/srf_nav/planners/) — `global_planner.hpp` (바탕, 등록부, 함께 쓰는 도우미)와 플러그인마다의 헤더
- [`src/planners/`](../../src/planners/) — 구현, `planner_plugins.cpp` (기본 등록부)
