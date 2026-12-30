[English](controller_server.md) · 한국어

# controller_server — 경로 따라가기 (속도 만들기)

> **요약**: `follow_path` 액션으로 경로를 받아, `controller_frequency`마다 지역 controller 플러그인으로 속도를 계산해 `cmd_vel`을 내고, 목표에 닿았는지, 로봇이 막혔는지를 정한다.

## 언제 쓰나

- 계획한 경로를 **실제 바퀴 속도로 바꿔 따라가야** 할 때 (bt_navigator가 부른다).
- 지역 controller(Pure Pursuit, DWB, MPPI, Rotation Shim, 또는 내 것)를 바꿔 끼우고 싶을 때.

## 그림

```mermaid
flowchart TD
  T["다음 차례를 기다림 (controller_frequency)<br/>200 ms까지"] --> X{"취소했나?"}
  X -- 예 --> XS["cmd_vel 0 · NONE '취소'"]
  X -- 아니오 --> PR{"새 목표가 왔나?"}
  PR -- 예 --> PRS["NONE '새 경로로 바뀌었다'<br/>(멈춤 명령 없음)"]
  PR -- 아니오 --> C{"local costmap과<br/>로봇 TF가 있나?"}
  C -- 아니오 --> W{"시작한 뒤 startup_wait 안인가?"}
  W -- 예 --> T
  W -- 아니오 --> F1["TF_ERROR"]
  C -- 예 --> TP["경로를 costmap 프레임으로 옮김<br/>(TF가 바뀔 때만 다시 계산)"]
  TP --> G{"끝까지 거리 ≤ xy_goal_tolerance이고<br/>|yaw 오차| ≤ yaw_goal_tolerance인가?"}
  G -- 예 --> OK["cmd_vel 0 · NONE (도착)"]
  G -- 아니오 --> R{"xy는 안, yaw만 밖인가?"}
  R -- 예 --> ROT["제자리에서 돈다<br/>w = clamp(gain·오차, ±final_rotation_speed)"]
  R -- 아니오 --> PC{"progress_checker를 지나나?"}
  PC -- 아니오 --> F2["FAILED_TO_MAKE_PROGRESS"]
  PC -- 예 --> PL["plugin.compute_velocity_commands()"]
  PL -- "ControllerError" --> F3["플러그인의 코드<br/>(보통 NO_VALID_CONTROL),<br/>failure_tolerance 뒤에는 PATIENCE_EXCEEDED"]
  PL --> NEAR["끝에서 goal_slowdown_dist (0.6 m) 안이고 앞으로 가면:<br/>v, w에 max(0.2, d/goal_slowdown_dist)을 곱함"]
  NEAR --> PUB["publish_command"]
  ROT --> PUB
  PUB --> T
```

`publish_command` 안의 차례:

```mermaid
flowchart LR
  A["(v, w)"] --> B["속도 제한<br/>speed_limit > 0이면<br/>값: |v| ≤ limit<br/>퍼센트: v × min(1, limit/100)"]
  B --> C["가속도 제한<br/>max_*_accel > 0이면<br/>앞의 명령 ± accel·주기"]
  C --> D["cmd_vel을 낸다"]
  D --> E["local_plan (2번에 한 번)<br/>feedback (4번에 한 번)"]
```

## 동작

1. **플러그인 준비**: `controller_plugins`의 id마다 `<id>.plugin`으로 플러그인을 만들고, 서버의 등록부를 넘긴 뒤(`set_registry`, Rotation Shim이 자기 주 controller를 만들 때 쓴다) `configure(*this, id)`를 부른다.
2. **목표 시작**: `controller_id`가 비었으면 `controller_plugins`의 **첫째**를 쓴다. 빈 경로 → `INVALID_PATH`. 경로의 프레임을 costmap 프레임으로 옮길 수 없으면 → `TF_ERROR`.
3. **주기**: 서버의 타이머가 `1/controller_frequency`마다 신호를 주고, 실행 루프가 신호를 기다렸다가 한 번 계산한다.
4. **로봇의 자세와 속도**: 자세는 local costmap의 `get_robot_pose()`(costmap 프레임 → `robot_base_frame` TF), 속도는 `odom` 토픽의 `twist`(선속도 x, y, z, 각속도 z)에서 온다.
5. **도착 확인**: 로봇과 마지막 경로점의 거리와 yaw 차이로 본다(goal checker는 서버에 들어 있다). 남은 경로도 짧아야 한다(≤ 2 × `xy_goal_tolerance`). 그래서 나가는 길에 자기 끝을 지나는 경로를 "도착"으로 보지 않는다. 한 번 닿으면 자리를 기억한다: 목표에서 도는 동안 도착을 잃지 않는다.
6. **마지막 돌기**: 자리는 허용 안인데 방향이 다르면, 플러그인을 부르지 않고 서버가 자기 P 제어로 돈다.
7. **Progress checker**: 기준 자세에서 `required_movement_radius` 이상 움직이거나 `required_angle` 이상 돌면 새 기준을 잡는다. 기준을 잡은 뒤 `movement_time_allowance`초 안에 그러지 못하면 목표가 실패한다. 마지막 돌기 동안에도 확인하고, 가고 있는 경로를 새 경로로 바꿔도(다시 계획) 처음부터 다시 세지 않는다.
8. **이미 지난 경로**: 플러그인이 경로를 보기 전에 로봇 뒤쪽을 잘라 낸다. 경로 위의 로봇 자리는 1 m씩 앞으로만 찾고 뒤로는 찾지 않는다.
9. **속도 제한**: `speed_limit` 토픽(costmap의 `speed_filter`가 낸다)을 따른다. 선속도에만 적용한다.

### 높이와 옆 움직임

- 플러그인이 만든 `linear.y`(`max_vel_y`를 준 DWB, MPPI `Omni`)는 `linear.x`와 같은 속도 제한, 가속도 제한, 끝에서 느려지기를 거쳐 나간다.
- `max_vel_z > 0`이면 높이를 따라간다(기본 `0`: 높이를 무시). `linear.z = altitude_gain × 높이 오차`를 ±`max_vel_z`로 자른 것이고, `altitude_lookahead_dist` 앞(3D 거리)의 경로점을 향한다.
- 높이 오차가 `general_goal_checker.z_goal_tolerance`를 넘으면, 다시 그 안에 들 때까지 로봇은 오르내리기만 한다(앞으로 가지 않는다).
- 이때는 도착에도 높이가 허용 안이어야 하고, 위아래 움직임도 나아간 것으로 친다.
- local costmap에 `voxel_layer`가 있으면 플러그인은 로봇 높이의 층에서 충돌을 본다.

## 인터페이스

### 액션 (서버)

| 이름 | 타입 | 목표를 받는 법 |
|---|---|---|
| `follow_path` | `nav2_msgs/FollowPath` | 늘 받는다. 받으면 가고 있던 목표를 밀어낸다 |

| Goal 필드 | 쓰임 |
|---|---|
| `path` | 따라갈 경로 (`header.frame_id`가 비었으면 costmap 프레임으로 본다) |
| `controller_id` | 플러그인 id (비었으면 = 첫째) |
| `goal_checker_id` | **무시한다** (goal checker가 하나뿐이다) |

Feedback: `distance_to_goal` (끝점까지의 직선 거리), `speed` (내보낸 선속도).

결과의 오류 코드 (`FollowPathResult`): `NONE`=0, `UNKNOWN`=100, `INVALID_CONTROLLER`=101, `TF_ERROR`=102, `INVALID_PATH`=103, `PATIENCE_EXCEEDED`=104 (`failure_tolerance` 뒤), `FAILED_TO_MAKE_PROGRESS`=105, `NO_VALID_CONTROL`=106. 실패하면 서버가 `cmd_vel` 0을 한 번 낸다. 취소의 `error_msg`는 `"취소"`, 새 목표에 밀려났을 때는 `"새 경로로 바뀌었다"`다.

### 토픽

| 방향 | 이름 (파라미터) | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` | 지금 속도 |
| 입력 | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | 0 = 제한 없음 |
| 출력 | `cmd_vel` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_CMD_VEL` (0.3 s보다 오래되면 버림) | 속도 명령 |
| 출력 | `local_plan` (`local_plan_topic`) | `nav_msgs/Path` | `QOS_DEFAULT` | 플러그인이 내다본 짧은 궤적 |

### 서비스

| 이름 | 타입 | 설명 |
|---|---|---|
| `controller_server/list_plugins` | `std_msgs/String` → `std_msgs/String` | JSON `{"current": id, "loaded": [{id, type, description}], "available": [{type, description}]}` |
| `controller_server/set_plugin` | `std_msgs/String` → `std_msgs/String` | 실행 중에 플러그인을 고른다: 불러온 id 나 available 의 type. 안 불러온 type 은 그때 불러온다 (id = 클래스 이름, 파라미터는 `<id>.*`). 다음 제어 주기부터 쓴다. 달리는 중에도 된다. 목표가 `controller_id` 를 적었으면 그것이 먼저다. 답: JSON `{"ok": true}` · `{"ok": false, "error": "..."}` |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `controller_plugins` | string[] | `["FollowPath"]` | 비면 안 됨 | 플러그인 id 목록 (읽기 전용) |
| `<id>.plugin` | string | `"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"` | 등록부에 있어야 함 | → [controllers.md](controllers_KO.md) (읽기 전용) |
| `controller_frequency` | double | `20.0` | > 0 | 계산하는 주기 (Hz. `set_parameters`로 바꾸면 타이머를 다시 만든다) |
| `odom_topic` | string | `"odom"` | | 읽기 전용 |
| `cmd_vel_topic` | string | `"cmd_vel"` | | mux를 쓰면 `cmd_vel_nav` |
| `local_plan_topic` | string | `"local_plan"` | | |
| `speed_limit_topic` | string | `"speed_limit"` | | 읽기 전용 |
| `final_rotation_gain` | double | `1.5` | > 0 | 마지막 돌기의 P gain |
| `final_rotation_speed` | double | `0.8` | > 0 | 마지막 돌기의 최대 각속도 (rad/s) |
| `max_linear_accel` | double | `0.0` | ≥ 0 | 0 = 가속도 제한 없음 (m/s²) |
| `max_angular_accel` | double | `0.0` | ≥ 0 | 0 = 가속도 제한 없음 (rad/s²) |
| `goal_slowdown_dist` | double | `0.6` | ≥ 0 | 끝에서 이보다 가까우면 20 %까지 느려진다 (m). 0 = 느려지지 않는다. 다른 로봇을 따라갈 때처럼 목표가 계속 새로 오면 줄인다 |
| `general_goal_checker.xy_goal_tolerance` | double | `0.25` | > 0 | 도착으로 치는 거리 (m) |
| `general_goal_checker.yaw_goal_tolerance` | double | `0.25` | > 0 | 도착으로 치는 각도 (rad) |
| `max_vel_z` | double | `0.0` | ≥ 0 | 최대 `linear.z` (m/s). 0 = 높이 제어 없음 |
| `altitude_gain` | double | `1.0` | > 0 | 높이 오차의 P gain |
| `altitude_lookahead_dist` | double | `0.5` | ≥ 0 | 경로의 얼마나 앞에서 목표 높이를 얻나 (m) |
| `general_goal_checker.z_goal_tolerance` | double | `0.15` | > 0 | 높이의 허용 (m), `max_vel_z > 0`일 때 쓴다 |
| `progress_checker.required_movement_radius` | double | `0.5` | > 0 | 이만큼 움직이면 "나아갔다" (m) |
| `progress_checker.movement_time_allowance` | double | `10.0` | > 0 | 나아가지 못해도 봐주는 시간 (s) |
| `progress_checker.required_angle` | double | `0.5` | > 0 | 이만큼 돌아도 "나아갔다" (rad) |
| `failure_tolerance` | double | `0.0` | ≥ 0 또는 −1 | 플러그인이 `NO_VALID_CONTROL`로 실패해도 목표가 실패하기까지 봐주는 시간 (s): 서버가 속도 0을 내고 다음 costmap으로 다시 해 보다가 `PATIENCE_EXCEEDED`로 실패한다. 0 = 바로 실패, −1 = 실패하지 않음 (Nav2와 같다). 까닭은 1초에 한 번 로그에 남고, 새 경로가 와도 시간을 다시 세지 않으며, 그동안 progress checker도 계속 돈다 |
| `startup_wait` | double | `1.0` | ≥ 0 | 목표가 시작된 뒤 costmap과 TF를 기다리는 시간 (s) |
| `enable_cmd_vel` · `enable_local_plan` | bool | `true` | | 그 토픽을 낸다. `cmd_vel`이 없으면 로봇은 서 있지만 목표는 살아 있다 |

## 예

```cpp
#include "srf_nav/nodes/controller_server_node.hpp"

// local_costmap: the std::unique_ptr<srf_nav::CostmapNode> made before (see the nav2 overview)
auto controller = std::make_unique<srf_nav::ControllerServerNode>(
    context, *local_costmap, "controller_server",
    std::map<std::string, srf_engine::ParamValue>{
        {"controller_plugins", std::vector<std::string>{"FollowPath"}},
        {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
        {"FollowPath.desired_linear_vel", 0.20},
        {"FollowPath.lookahead_dist", 0.35},
        {"cmd_vel_topic", std::string("cmd_vel_nav")},
        {"controller_frequency", 50.0},
        {"general_goal_checker.xy_goal_tolerance", 0.20},
        {"general_goal_checker.yaw_goal_tolerance", 0.35}});
```

액션 없이 같은 스레드에서 경로를 끝까지 따라가려면 `controller->follow_path(goal)`을 부른다(끝날 때까지 돌아오지 않는다).

## ROS 2 Nav2와 견주면

- **같은 것**: 액션과 그 오류 코드(100–106), `controller_plugins` + `<id>.plugin`, `progress_checker.*`와 `general_goal_checker.*` 이름, SpeedLimit의 약속(0 = 없음, `percentage`).
- **다른 것**:
  - goal checker와 progress checker는 플러그인이 아니다. **하나씩 서버 안에 고정**되어 있다.
  - 자리는 맞는데 방향이 다르면 **서버 자신이 제자리에서 돈다** (Nav2에서는 플러그인이 한다).
  - 끝에 가까우면 느려지는 규칙이 서버에 들어 있다 (`goal_slowdown_dist`).
  - 퍼센트 속도 제한은 "최고 속도의 몇 퍼센트"가 아니라 **계산한 선속도**에 곱한다. 각속도는 제한하지 않는다.
  - 가속도 제한(`max_*_accel`)을 서버에서 걸 수 있다 (velocity_smoother를 쓰면 0으로 둔다).

## 주의할 점과 한계

- 큐에서 기다리는 더 새로운 경로도 가고 있는 것을 밀어낸다.
- 새 목표에 밀려날 때는 `cmd_vel` 0을 내지 않는다(새 목표가 바로 이어서 속도를 내기 때문이다). 그 새 목표가 바로 실패하면 그 실패가 0을 낸다.
- `odom`이 오지 않으면 플러그인은 속도 0을 받는다(가속도 제한을 쓰는 DWB나 RPP의 돌기가 이상하게 움직일 수 있다).
- 도착 확인은 **마지막 경로점**을 기준으로 한다. 경로 끝의 yaw를 목표 yaw로 맞춰 주는 planner_server가 없으면 방향 확인이 뜻대로 되지 않을 수 있다.

## 관련 문서

- [nav2 개요](README_KO.md) · [controllers.md](controllers_KO.md) · [costmap.md](costmap_KO.md) · [bt_navigator.md](bt_navigator_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md) — velocity_smoother · collision_monitor · twist_mux

## 소스 위치

- [`include/srf_nav/nodes/controller_server_node.hpp`](../../include/srf_nav/nodes/controller_server_node.hpp)
- [`src/nodes/controller_server_node.cpp`](../../src/nodes/controller_server_node.cpp)
