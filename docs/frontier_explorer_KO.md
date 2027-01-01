[English](frontier_explorer.md) · 한국어

# frontier_explorer — 모르는 곳을 스스로 돌아다니며 지도를 채운다

> **요약**: SLAM이 만드는 `map`에서 **frontier**(아는 빈 칸과 모르는 칸의 경계)를 찾아 가장 좋은 곳으로 `navigate_to_pose`를 보내고, frontier가 없어지거나 시간이 다 될 때까지 되풀이한다. `explore` 액션으로 시작하고 취소한다. ROS의 `explore_lite`(m-explore)를 본떴다.

## 언제 쓰나

- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) `mapping` 모드에서 **사람이 몰지 않고** 지도 전체를 채우고 싶을 때.
- LLM이나 스케줄러 같은 윗단이 액션 하나로 "이 방을 탐사해"라고 하고 싶을 때.

## 그림

```mermaid
flowchart LR
    U["부르는 쪽<br/>(ActionClient 'explore')"] -- "goal JSON" --> FE[frontier_explorer]
    M["map (latched)<br/>cartographer"] --> FE
    TF["tf: map → base_footprint"] --> FE
    FE -- "navigate_to_pose 액션" --> BT[bt_navigator]
    FE -- "feedback / result JSON" --> U
```

frontier란:

```mermaid
flowchart LR
    subgraph 지도
      A["■ 벽 (≥50)"]
      B["□ 아는 빈 칸 (0~49)"]
      C["? 모르는 칸 (-1)"]
      F["★ frontier = 위, 아래, 왼쪽, 오른쪽에<br/>?가 있는 빈 칸"]
    end
    B --- F --- C
```

탐사 한 번:

```mermaid
flowchart TD
    S[goal을 받음 · blacklist를 비움] --> L{취소 요청이 있나?}
    L -- 예 --> RC["결과: cancelled"]
    L -- 아니오 --> T{"지난 시간 > max_seconds?"}
    T -- 예 --> RT["결과: time (ok=true)"]
    T -- 아니오 --> G{지도와 로봇 TF가 있나?}
    G -- 아니오 --> W{"10초 넘게 계속 없나?"}
    W -- 예 --> RN["결과: no_map / no_tf"]
    W -- 아니오 --> SL[0.2초 기다림] --> L
    G -- 예 --> FF["frontier 찾기 (min_frontier칸 이상)<br/>blacklist 반지름 안의 것은 뺀다"]
    FF --> E{남은 frontier가 있나?}
    E -- 없음 --> RD["결과: complete (ok=true)"]
    E -- 있음 --> FB[feedback을 낸다 · 첫 곳으로 navigate_to_pose]
    FB --> WAIT["replan_period마다 확인"]
    WAIT --> C1{주행이 끝났나?}
    C1 -- 성공 --> BL1[목표를 blacklist에] --> L
    C1 -- 실패 --> BL2["failed++ · blacklist"] --> L
    C1 -- 가는 중 --> C2{"목표가 아직 frontier인가?<br/>goal_timeout을 넘었나?"}
    C2 -- "이미 봤다" --> CN[주행 취소 · 도착한 것으로 침] --> BL1
    C2 -- "시간 초과" --> CT[주행 취소] --> BL2
    C2 -- 계속 --> WAIT
```

## 동작

### 1. frontier 찾기 (`find_frontiers`)

1. 빈 칸(0 ≤ 값 < 50) 가운데 **네 이웃**(위, 아래, 왼쪽, 오른쪽)에 모르는 칸(−1)이 있는 것을 frontier 칸으로 표시한다(지도의 맨 바깥 줄은 건너뛴다).
2. frontier 칸을 **8방향 이웃**으로 묶는다. `min_size`(= goal의 `min_frontier`)칸보다 작은 묶음은 버린다.
3. 묶음마다 무게중심에 가장 가까운 **실제 frontier 칸**을 목표 자리로 쓴다(무게중심 자체는 벽 속일 수 있다). 지도 좌표로 바꿀 때 지도 원점의 회전을 적용한다.
4. `거리 (m) − 크기 (칸) × 해상도`가 작은 차례로 늘어놓는다 — **가깝고 큰** 것이 먼저다.

### 2. 목표를 보내고 지켜보기

- 첫 frontier로 `navigate_to_pose`를 보낸다. 방향은 로봇에서 목표를 바라보는 쪽이다.
- `replan_period`초마다 결과를 보고, 아직 가는 중이면 **지금 지도에서** frontier를 다시 찾는다.
  - 목표에서 `blacklist_radius` 안에 frontier가 남아 있지 않으면 가는 길에 이미 본 것이다 → 주행을 취소하고 도착한 것으로 친다.
  - 이 목표에 `goal_timeout`초 넘게 썼으면 → 취소하고 실패로 센다.
- 끝난 목표는 성공이든 실패든 **blacklist**에 들어간다. 그 뒤로 blacklist 점에서 `blacklist_radius` 안의 frontier는 고르지 않는다(센서가 볼 수 없는 곳을 자꾸 고르지 않게). 실패는 `failed`에도 센다: `goal_timeout`, 예외, 또는 `Succeeded`와 `error_code` 0으로 끝나지 않은 `navigate_to_pose` 목표(bt_navigator는 계획이나 따라가기의 실패를 `error_code`가 있는 `Succeeded`로 알린다).
- `navigate_to_pose` 서버가 없는 것 같은 예외가 나면 실패로 세고 0.5초 쉰 뒤 넘어간다.

### 3. 지도나 TF가 잠깐 없을 때 (`missing_since`)

아직 지도를 받지 못했거나 `map → base_footprint` TF를 읽을 수 없으면 바로 그만두지 않고 0.2초씩 기다린다. 처음 없어진 때(`missing_since`)부터 **10초 넘게 계속** 없을 때만 `no_map`(지도 없음)이나 `no_tf`(TF 없음)로 끝낸다. 중간에 한 번이라도 읽으면 다시 센다.

### 4. 끝내기

- 남은 frontier가 없다 → `complete` (ok=true)
- `max_seconds`를 넘었다 → `time` (ok=true)
- 취소했다 → `cancelled` (ok=false, 액션 상태 `Canceled`). 가는 중이면 0.1초 안에 취소를 알아챈다
- 가던 `navigate_to_pose` 목표를 다른 쪽이 취소했거나(뷰어의 "취소 / 정지") 다른 목표를 보냈다 → 이것도 `cancelled`. 다음 frontier로 가지 않는다
- 위의 3번 → `no_map` / `no_tf` (ok=false)

## 인터페이스

### 액션

| 이름 | Goal / Feedback / Result 타입 |
|---|---|
| 노드 이름 (기본 `explore`) | `std_msgs/String` / `std_msgs/String` / `std_msgs/String` (모두 JSON 글) |

| 종류 | JSON | 설명 |
|---|---|---|
| Goal | `{"max_seconds": 300, "min_frontier": 5}` | 둘 다 없어도 된다. 기본 300초, 5칸 |
| Feedback | `{"goal": [x, y], "frontiers": n, "goals": k, "elapsed": s}` | 새 목표를 고를 때마다 |
| Result | `{"ok": true, "reason": "complete", "goals": k, "failed": f, "elapsed": s}` | `reason`: `complete`·`time`·`cancelled`·`no_map`·`no_tf` |

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `map_topic`의 값 (기본 `map`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | SLAM 지도 |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | 로봇 자세 |
| 출력 | `explore_status` | `std_msgs/String` | `QOS_LATCHED` | `idle` · `exploring frontiers=<n>` · 끝난 까닭(`reason`). SLAM 패널은 이것을 내는 App 에서만 단추를 보인다 |

### 부르는 액션

| 이름 | 타입 |
|---|---|
| `navigate_to_pose` | `srf_nav::NavigateToPoseGoal` / `Feedback` / `Result` ([nav2](nav2/README_KO.md)) |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `map_topic` | string | `"map"` | | 읽기 전용 (만들 때 읽는다) |
| `global_frame` | string | `"map"` | | |
| `robot_base_frame` | string | `"base_footprint"` | | |
| `blacklist_radius` | double | `0.5` | > 0 | blacklist와 "이미 봤다" 확인에 쓰는 반지름 (m) |
| `replan_period` | double | `3.0` | > 0 | 진행을 확인하는 주기 (s) |
| `goal_timeout` | double | `60.0` | > 0 | 목표 하나에 쓰는 최대 시간 (s) |

## 뷰어에서

웹 뷰어의 **SLAM** 패널에 "지도 혼자 만들기" 단추가 있다. SLAM이 꺼져 있으면 켜고, 대상마다 길어야 한 시간짜리 `explore` goal을 보내며, 다시 누르면 멈춘다. Qt와 터미널에는 이 단추가 없다.

## 예

```cpp
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_nav/nodes/frontier_explorer_node.hpp"

nodes.push_back(std::make_unique<srf_nav::FrontierExplorerNode>(context));   // action name "explore"

// Elsewhere (requires cartographer mode=mapping and nav2 running)
srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> explore(context, "explore");
auto goal = explore.send_goal(srf_engine::msgs::String{R"({"max_seconds": 600})"},
                              [](const srf_engine::msgs::String& feedback) { std::printf("%s\n", feedback.data.c_str()); });
const srf_engine::ActionResult outcome = goal->result();          // waits until done
const auto* text = std::any_cast<srf_engine::msgs::String>(&outcome.result);
auto result = srf_engine::Json::parse(text ? text->data : "").value_or(srf_engine::Json());
// result["reason"].as_string() == "complete"
```

`find_frontiers(grid, robot_x, robot_y, min_size)`는 노드 없이 보통 함수로도 쓸 수 있다.

## ROS 2와 다른 점

- `explore_lite`는 토픽으로 계속 돌고 `resume` 토픽으로 멈춘다. SRF는 **액션**으로 시작하고 취소하며 결과(까닭, 목표 수, 실패 수)를 돌려준다.
- costmap이 아니라 `map`(OccupancyGrid)을 바로 본다. 50보다 작은 값을 빈 곳으로 본다.
- 비용 함수가 단순하다: `거리 − 크기 × 해상도` (explore_lite의 `potential_scale`, `gain_scale`, `orientation_scale` 파라미터가 없다).
- 가는 길에 목표가 보이면 바로 다음으로 넘어간다.

## 주의할 점과 한계

- 흐른 시간(`max_seconds`, `goal_timeout`, 10초 기다림)은 **실제 시계(steady_clock)** 로 잰다. 시뮬레이션 시간이 더 빨리 흘러도 실제 초로 지난다.
- 로봇 자세는 `now() − 0.05 s` 시각의 TF에서 읽는다. TF가 그보다 오래되면 찾지 못해 "TF 없음"으로 기다린다.
- blacklist는 goal마다 비운다. 한 번에 goal 하나만 돈다(SRF ActionServer는 goal을 차례로 돌린다).

## 관련 문서

- [cartographer](https://github.com/dooboostore-robotics/srf-cartographer/blob/main/README_KO.md) — `mapping` 모드
- [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) — 탐사한 뒤 지도 저장
- [nav2](nav2/README_KO.md) — `navigate_to_pose`
- [엔진 안내: 액션](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md#액션)

## 소스 위치

- [`include/srf_nav/nodes/frontier_explorer_node.hpp`](../include/srf_nav/nodes/frontier_explorer_node.hpp)
- [`src/nodes/frontier_explorer_node.cpp`](../src/nodes/frontier_explorer_node.cpp)
- 테스트: [`tests/test_explore.cpp`](../tests/test_explore.cpp)
