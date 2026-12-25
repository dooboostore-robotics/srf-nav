[English](collision_monitor.md) · 한국어

# collision_monitor — 마지막 안전 단계 (속도 명령을 라이다로 확인)

> **요약**: 하드웨어에 닿기 바로 앞에서 속도 명령을 **라이다 점 + 로봇 둘레의 다각형/원**으로 확인한다. 구역은 속도에 따라 모양을 바꿀 수 있다(`velocity_polygon`). 장애물이 구역 안에 있으면 멈추거나(`stop`), 느리게 하거나(`slowdown`), 제한해서(`limit`) `cmd_vel`에 낸다. nav2 `collision_monitor`의 작은 판이다.

## 언제 쓰나

- 지도에 없는 장애물(사람, 상자)에 **planner와 따로** 반응해야 할 때.
- 사람이 몰 때도 벽에 부딪히지 않게 하고 싶을 때.
- 센서가 끊기면 로봇이 **안전하게 멈추기를** 바랄 때 (`source_timeout`).

## 그림

```mermaid
flowchart LR
    I["cmd_vel_mux<br/>(속도 명령)"] --> C[collision_monitor]
    S["scan<br/>(LaserScan)"] --> C
    TF["tf / tf_static"] --> C
    TP["cmd_vel_teleop<br/>(사람이 모는지 알아챔)"] -.-> C
    C -- "cmd_vel" --> HW[하드웨어]
    C -- "collision_status<br/>(String, latched)" --> UI[뷰어 / 로그]
```

로봇을 위에서 본 기본 구역 (`base_footprint` 기준, x = 앞):

```mermaid
flowchart TB
    subgraph PolygonSlow["PolygonSlow (slowdown): x 0~0.5, y ±0.2"]
      subgraph PolygonStop["PolygonStop (stop): x 0~0.3, y ±0.15"]
        R((로봇 원점))
      end
    end
```

```mermaid
flowchart TD
    A[cmd_vel_in이 온다] --> E{enabled?}
    E -- 아니오 --> PASS[그대로 통과<br/>상태 disabled]
    E -- 예 --> T{"ignore_collision_during_teleop이고<br/>teleop_timeout 안에 사람 조종이 있었나?"}
    T -- 예 --> PASS2[그대로 통과<br/>상태 teleop]
    T -- 아니오 --> F{"모든 source가 source_timeout 안에<br/>관측을 보냈나?"}
    F -- 아니오 --> STOP["0을 낸다<br/>no fresh observation: stop"]
    F -- 예 --> P[구역마다 점이 min_points개 이상인지 본다]
    P --> ESC[stop이면 빠져나오기 예외를 적용]
    ESC --> BEST[가장 느린 결과를 고른다] --> OUT[cmd_vel + 상태를 낸다]
```

## 동작

1. **관측 만들기**: `observation_sources`의 source마다 `LaserScan`을 받아 TF로 `base_frame_id`로 옮긴 2D 점 목록을 만든다. `range_min`보다 가깝거나, `min(range_max, max_observation_range)`보다 멀거나, 무한대인 점은 버린다. TF를 찾지 못한 scan은 버린다. scan의 stamp가 0이면 지금 시각을 쓴다.
2. **새것인지 확인**: 명령이 왔을 때 관측이 없거나 `source_timeout`초보다 오래된 source가 하나라도 있으면 **늘 0을 낸다**.
3. **구역 확인**: 켜진 구역마다, 점이 `min_points`개 이상 들어 있으면 그 구역의 동작을 적용한다.
   - `stop` → (0, 0)
   - `slowdown` → 선속도와 각속도 × `slowdown_ratio`
   - `limit` → `±linear_limit`, `±angular_limit`로 자른다
   - `approach` → 지금은 `slowdown`과 똑같이 다룬다 (nav2 같은 충돌까지의 시간 계산이 없다)
   - `velocity_polygon` 구역은 먼저 명령에 맞는 모양을 고른다 ([아래](#속도에-따라-달라지는-구역)).
4. **빠져나오기 예외** (`stop` 구역이 막을 때만, `velocity_polygon`에는 절대 없음):
   - 앞 구역(x > 0인 꼭짓점이 있는 구역)이 막았고 명령이 **뒤로**이면 `reverse_escape_ratio`만큼 뒤로 가게 한다.
   - 명령이 **제자리 돌기**(선속도 ≈ 0)이고 가장 가까운 점이 `rotation_clearance` 이상 떨어져 있으면 각속도 × `rotation_escape_ratio`로 돌게 한다.
   (벽 앞에 멈춘 로봇이 빠져나올 수 있게 하는 것이다.)
5. **결과 고르기**: 모든 구역의 결과 가운데 선속도의 절댓값이 가장 작은 것을 낸다(같으면 각속도가 작은 것).
   - **옆으로 가는 명령** (`linear.y ≠ 0`): 가는 방향이 "앞"이 되도록 점들을 돌리고, 나온 속도 비율을 `linear.x`와 `linear.y`에 적용한다. 구역은 돌리지 않으므로 길쭉한 구역에서는 어림이다. `velocity_polygon` 구역은 점을 있는 그대로 본다.
   - `linear.z`는 확인하지 않고 지나간다("no fresh observation"일 때만 0).
6. **사람 조종 때 건너뛰기**: `ignore_collision_during_teleop=true`면, `teleop_topic`(또는 `ignore_topics`의 토픽)이 지난 `teleop_timeout`초 안에 명령을 받은 동안 확인을 끈다(명령 자체는 여전히 `cmd_vel_in_topic`에서 온다. teleop 토픽은 "사람이 몰고 있다"를 아는 데만 쓴다).
7. **상태**: `"enabled"`, `"disabled"`, `"enabled | PolygonStop: stop"`, `"enabled | no fresh observation: stop"`, `"enabled | teleop: collision check off"` 같은 글을 latched로, **바뀔 때만** 낸다.

## 인터페이스

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `cmd_vel_in_topic`의 값 (기본 `cmd_vel_mux`) | `geometry_msgs/Twist` | `QOS_COMMAND` | 확인할 명령 |
| 입력 | `<source>.topic`의 값 (기본 `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | 관측 |
| 입력 | `teleop_topic`의 값 (기본 `cmd_vel_teleop`) | `geometry_msgs/Twist` | `QOS_COMMAND` | 사람이 모는지 알아채기 |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | scan → 몸 변환 |
| 출력 | `cmd_vel_out_topic`의 값 (기본 `cmd_vel`) | `geometry_msgs/Twist` | `QOS_CMD_VEL` (0.3 s보다 오래되면 버림) | 안전한 명령 |
| 출력 | `status_topic`의 값 (기본 `collision_status`) | `std_msgs/String` | `QOS_LATCHED` | 상태 글 |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `base_frame_id` | string | `"base_footprint"` | | 구역의 프레임 |
| `cmd_vel_in_topic` | string | `"cmd_vel_mux"` | | 읽기 전용 |
| `cmd_vel_out_topic` | string | `"cmd_vel"` | | |
| `teleop_topic` | string | `"cmd_vel_teleop"` | | 읽기 전용 |
| `status_topic` | string | `"collision_status"` | | |
| `source_timeout` | double | `2.0` | > 0 | 관측이 이보다 오래되면 멈춘다 (s) |
| `teleop_timeout` | double | `0.5` | > 0 | 사람이 몰고 있다고 보는 시간 (s) |
| `max_observation_range` | double | `1.5` | > 0 | 이보다 먼 점은 무시한다 (m) |
| `reverse_escape_ratio` | double | `0.3` | 0~1 | 앞이 막혔을 때 뒤로 갈 수 있는 비율 |
| `rotation_clearance` | double | `0.22` | ≥ 0 | 제자리 돌기를 허락하는 가장 작은 거리 (m) |
| `rotation_escape_ratio` | double | `0.5` | 0~1 | 허락하는 제자리 돌기의 비율 |
| `enabled` | bool | `true` | | 끄면 명령이 그대로 지나간다 (실행 중에 바꿀 수 있다) |
| `ignore_collision_during_teleop` | bool | `false` | | 사람이 모는 동안 확인을 끈다 |
| `ignore_topics` | string[] | `[]` | | `teleop_topic`처럼 다룰 다른 `Twist` 토픽들 (읽기 전용) |
| `slowdown_rotation` | bool | `true` | | `false`: slowdown 구역이 제자리 돌기를 늦추지 않는다 |
| `polygons` | string[] | `["PolygonStop", "PolygonSlow"]` | | 구역 이름 목록 (읽기 전용) |
| `observation_sources` | string[] | `["scan"]` | | source 이름 목록 (읽기 전용) |
| `enable_cmd_vel` · `enable_collision_status` | bool | `true` | | 그 토픽을 낸다. `cmd_vel`이 없으면 로봇이 선다(먼저 0을 한 번 보낸다). 확인만 끄려면 `enabled`를 쓴다 |

구역마다 (`<zone>.` 앞붙이):

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `type` | string | `PolygonStop`/`PolygonSlow`: `"polygon"`, 나머지: `"circle"` | `polygon`·`circle`·`velocity_polygon` | `velocity_polygon`은 만들 때 정한다: 도는 동안 이것으로, 또는 이것에서 바꿀 수 없다 |
| `points` | double[] | Stop: `[0.3, 0.15, 0.3, -0.15, 0.0, -0.15, 0.0, 0.15]`<br/>Slow: `[0.5, 0.2, 0.5, -0.2, 0.0, -0.2, 0.0, 0.2]`<br/>나머지: `[]` | 비었거나 x,y 쌍이 셋 이상 | `[x1, y1, x2, y2, …]` |
| `radius` | double | `0.3` | > 0 | 원의 반지름 |
| `action_type` | string | Stop: `"stop"`, Slow: `"slowdown"`, 나머지: `"stop"` | `stop`·`slowdown`·`limit`·`approach` | |
| `min_points` | int | `4` | > 0 | 점이 이만큼 들어 있을 때만 반응한다 |
| `slowdown_ratio` | double | `0.3` | 0~1 | |
| `linear_limit` | double | `0.1` | ≥ 0 | `limit`용 (m/s) |
| `angular_limit` | double | `0.5` | ≥ 0 | `limit`용 (rad/s) |
| `enabled` | bool | `true` | | 구역을 켜고 끈다 |

`type`이 `velocity_polygon`일 때만 (이름과 뜻은 Nav2와 같다):

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `<zone>.velocity_polygons` | string[] | 꼭 필요 | 작은 다각형들의 이름, 살펴보는 차례대로 (읽기 전용) |
| `<zone>.holonomic` | bool | `false` | `false`: `linear_min`/`linear_max`를 `linear.x`와 견준다(음수 = 뒤로). `true`: 속력 √(x² + y²)과 견주고 방향도 본다 (읽기 전용) |
| `<zone>.<sub>.points` | double[] | 꼭 필요 | 그 모양, `[x1, y1, x2, y2, …]` (`<zone>.points`는 쓰지 않는다) |
| `<zone>.<sub>.linear_min` · `linear_max` | double | 꼭 필요 | m/s, 양 끝을 포함한다 |
| `<zone>.<sub>.theta_min` · `theta_max` | double | 꼭 필요 | rad/s, 양 끝을 포함한다 |
| `<zone>.<sub>.direction_start_angle` · `direction_end_angle` | double | `-π` · `π` | `holonomic`일 때만: 가는 방향 (rad). 시작 > 끝이면 ±π를 건너간다 |

source마다: `<source>.topic` (string, 기본: source 이름, 읽기 전용).

위의 구역별 값은 모두 명령마다 읽으므로, `collision_monitor/set_parameters`로 바꾸면 다음 명령부터 듣는다.

## 속도에 따라 달라지는 구역

앞 구역은 뒤쪽 모서리를 보지 못한다. 로봇이 제자리에서 돌면 뒤쪽 모서리가 바깥으로 휘둘러진다. `velocity_polygon` 구역은 명령이 범위 안에 드는 첫 작은 다각형을 골라 그것만 확인한다. **맞는 것이 하나도 없으면 로봇이 멈춘다** (상태 `<zone>: velocity not covered: stop`). Nav2와 같다. 그러니 마지막 것은 모든 속도를 덮어야 한다.

Nav2에는 예외가 없다: `stop`은 벽에서 멀어지는 돌기까지 명령 전체를 0으로 만든다. 그래서 양쪽 돌기에 모양을 하나만 쓰면 로봇이 벽 옆에 갇힌다. 방향마다 작은 다각형을 따로 주고, 그 방향으로 돌 때 몸이 쓸고 가는 자리만 넣는다. 아래 모양은 x −0.197…0.069, y ±0.133인 몸(축이 앞쪽에 있는 차동 구동 로봇)에 네 모서리를 20° 돌린 것을 더한 것이다:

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

- 각도(여기서는 20°)는 로봇이 완전히 설 때까지 도는 양을 덮어야 한다: 각속도 × 늦음 + 멈추는 동안. 클수록 안전하고 더 자주 막는다.
- 모양에는 몸이 들어 있다: 라이다가 로봇 자신의 일부(팔, 기둥)를 `min_points`개 이상의 점으로 보면 로봇이 영영 멈춘다. 그 자리는 모양에서 뺀다.
- 가까운 두 벽 사이에서는 양쪽 돌기가 다 막힐 수 있다. 그때는 앞이나 뒤로 가는 것이 빠져나오는 길이다.
- `rotation_clearance`와 뒤로 빠져나오기는 다른 구역에 그대로 남는다. `velocity_polygon`을 약하게 하지는 않는다: 구역마다 따로 판단하고 가장 느린 결과가 이긴다. `slowdown_rotation`도 이 구역에는 적용하지 않는다.
- 양쪽 돌기에 이런 구역을 두었으면 `rotation_clearance: 0.0`, `rotation_escape_ratio: 1.0`으로 한다. 그러면 앞의 `stop` 구역이 제자리 돌기를 거리 하나로 판단하지 않고, 위의 모양들만 판단한다. 돌기용 `velocity_polygon`이 없으면 절대 0으로 하지 않는다.

이 몸으로 잰 것이다. `slowdown_rotation: false`, 앞 구역 x 0…0.13, y ±0.14. 몸에서 0.5–10.5 cm 떨어진 곧은 벽 하나가 있는 가상 장면 300개에서 제자리로 90° 돌라고 했다.

| | 벽에 닿음 | 끝냄 | 멈춤 | 멈춘 뒤 어느 쪽으로도 돌 수 없음 |
|---|---|---|---|---|
| 앞 구역만 | 52 | 176 | 72 | 72 |
| + `Turn` | 0 | 175 | 125 | 73 |
| + `Turn`, `rotation_clearance` 0, `rotation_escape_ratio` 1 | 1 | 204 | 95 | 8 |

## 예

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

실행 중에 끄고 켜려면 `collision_monitor/set_parameters`로 `enabled`를 바꾼다([파라미터 서비스](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/README_KO.md#파라미터-서비스)).

## ROS 2와 다른 점

- 관측 source는 `LaserScan`만 받는다 (PointCloud나 Range는 없다).
- `approach` 동작은 충돌까지의 시간을 계산하지 않고 `slowdown`처럼 다룬다.
- 토픽으로 구역을 바꾸는 입력(`polygon_sub_topic`)이 없다.
- `velocity_polygon`: `points`가 글이 아니라 숫자를 늘어놓은 목록이다.
- 대신 `polygon`과 `circle` 구역에는 **뒤로 가기와 제자리 돌기로 빠져나오는 예외**와 **사람이 모는 동안 건너뛰기**가 있다.
- 명령이 들어올 때만 낸다 (자기 타이머가 없다).

## 주의할 점과 한계

- 구역 목록(`polygons`), source, 구독하는 토픽 이름(`cmd_vel_in_topic`, `teleop_topic`, `ignore_topics`, `<source>.topic`)은 읽기 전용이다: 만들 때 정해진다. 구역의 모양, 반지름, 동작, 제한을 비롯한 나머지는 실행 중에 바꿀 수 있다.
- 상태 글에는 `limit`와 `approach`도 `"slowdown"`으로 나온다.
- 라이다의 `range_min`보다 가까운 점은 어느 구역에도 보이지 않는다.
- scan과 몸 사이의 TF(`base_footprint → base_scan`)가 없으면 관측이 생기지 않아 로봇이 **계속 멈춰 있다**. [robot_state_publisher](https://github.com/dooboostore-robotics/srf-tf/blob/main/docs/robot_state_publisher_KO.md)부터 확인한다.
- `enabled=false`인 동안 받은 scan은 버리므로, 다시 켠 바로 뒤에는 "no fresh observation"으로 잠깐 멈출 수 있다.

## 관련 문서

- [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md) → [velocity_smoother](velocity_smoother_KO.md) → **collision_monitor** → 하드웨어
- [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md) — 지도 위의 금지 구역과 속도 구역 (계획 단계에서 쓴다)
- [nav2](nav2/README_KO.md)

## 소스 위치

- [`include/srf_nav/nodes/collision_monitor_node.hpp`](../include/srf_nav/nodes/collision_monitor_node.hpp)
- [`src/nodes/collision_monitor_node.cpp`](../src/nodes/collision_monitor_node.cpp)
