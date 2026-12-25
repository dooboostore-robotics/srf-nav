[English](behavior_server.md) · 한국어

# behavior_server — 복구 동작 (돌기, 뒤로 가기, 기다리기)

> **요약**: 액션 셋을 준다: `spin`(제자리 돌기), `backup`(뒤로 가기), `wait`(기다리기). `cmd_vel_nav`에 속도를 내고, 얼마나 돌았거나 갔는지는 `odom`으로 잰다.

## 언제 쓰나

- bt_navigator가 경로를 따라가지 못했을 때 **막힌 데서 빠져나오려고** (저절로 부른다).
- "제자리에서 반 바퀴"나 "30 cm 뒤로" 같은 간단한 움직임이 직접 필요할 때.

## 그림

```mermaid
flowchart TD
  S["목표를 받음"] --> L{"50 ms마다"}
  L --> C{"취소했나?"}
  C -- 예 --> Z1["cmd_vel 0 · '취소'"]
  C -- 아니오 --> T{"지난 시간 ≥ time_allowance?"}
  T -- 예 --> Z2["cmd_vel 0 · TIMEOUT"]
  T -- 아니오 --> D{"목표한 만큼 했나?<br/>(spin: 모은 회전 ≥ |target_yaw|<br/>backup: 모은 거리 ≥ |backup_dist|)"}
  D -- 예 --> Z3["cmd_vel 0 · NONE"]
  D -- 아니오 --> K{"몸이 벽에 부딪히나?<br/>(local costmap + footprint)"}
  K -- 예 --> Z4["cmd_vel 0 · COLLISION_AHEAD / COLLISION"]
  K -- 아니오 --> P["속도를 낸다<br/>spin: w = ±max_ang<br/>backup: v = −|backup_speed|"]
  P --> O["odom으로 모은 양을 고침 · feedback"]
  O --> L
```

## 동작

- **spin**: `target_yaw`의 부호 방향으로 각속도 `max_ang`를 계속 낸다. 돌 때마다 `odom` yaw가 바뀐 만큼(절댓값)을 더하고, 합이 `|target_yaw|`에 닿으면 멈춘다.
- **backup**: 선속도 `−|backup_speed|`를 낸다. `odom` 위치가 움직인 거리를 더하고 `|backup_dist|`에 닿으면 멈춘다.
- **충돌 확인** (spin, backup): local costmap을 주어 만든 노드이고 **그리고** 그 costmap에 `footprint`가 있을 때만 한다. 많아야 `simulate_ahead_time` 동안(남은 각도나 거리를 넘지 않게) 움직임을 미리 돌려 보고, 테두리가 254 칸(높이 층이 있으면 로봇 높이의 층)에 닿으면 그만둔다.
- **wait**: `wait_duration`초 동안 feedback(`time_left`)만 내고, 그다음 `cmd_vel` 0을 한 번 낸다.
- 어느 경우든(성공, 시간 초과, 충돌, 취소) 끝날 때 `cmd_vel` 0을 낸다.

## 인터페이스

### 액션 (서버)

| 이름 | 타입 | Goal (기본값) | Feedback | 오류 코드 |
|---|---|---|---|---|
| `spin` | `nav2_msgs/Spin` | `target_yaw` (π), `time_allowance` (10 s) | `angular_distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=402, `COLLISION_AHEAD`=403 |
| `backup` | `nav2_msgs/BackUp` | `backup_dist` (0.3 m), `backup_speed` (0.1 m/s), `time_allowance` (10 s) | `distance_traveled`, `total_elapsed_time` | `NONE`=0, `TIMEOUT`=412, `COLLISION`=413 |
| `wait` | `nav2_msgs/Wait` | `wait_duration` (1 s) | `time_left` | `NONE`=0 |

취소하면 액션 상태 `Canceled`와 `error_msg="취소"`로 끝난다.

### 토픽

| 방향 | 이름 (파라미터) | 타입 | QoS |
|---|---|---|---|
| 입력 | `odom` (`odom_topic`) | `nav_msgs/Odometry` | `QOS_SENSOR_DATA` |
| 출력 | `cmd_vel_nav` (`cmd_vel_topic`) | `geometry_msgs/Twist` | `QOS_COMMAND` |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `cmd_vel_topic` | string | `"cmd_vel_nav"` | | 속도를 낼 토픽 |
| `odom_topic` | string | `"odom"` | | 읽기 전용 |
| `max_ang` | double | `1.0` | > 0 | spin의 각속도 (rad/s) |
| `max_lin` | double | `0.1` | > 0 | 선언만 있고 **쓰지 않는다** (backup은 goal의 `backup_speed`를 쓴다) |
| `simulate_ahead_time` | double | `2.0` | ≥ 0 | 충돌을 미리 보는 시간 (s) |
| `enable_cmd_vel` | bool | `true` | | 속도를 낸다. 끄면 복구가 로봇을 움직이지 않는다 |

확인을 켜려면 local costmap을 넘긴다: `BehaviorServerNode(context, local_costmap, "behavior_server", params)`.

## 예

```cpp
#include "srf_nav/nodes/behavior_server_node.hpp"

auto behavior = std::make_unique<srf_nav::BehaviorServerNode>(
    context, "behavior_server",
    std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_topic", std::string("cmd_vel_nav")}});

// Spin half a turn directly
srf_engine::ActionClient<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>
    spin(context, srf_nav::SPIN_ACTION);
srf_nav::SpinGoal goal;
goal.target_yaw = 3.14159;
goal.time_allowance = 8.0;
spin.send_goal(goal)->result(10.0);
```

## ROS 2 Nav2와 견주면

- **같은 것**: 액션 이름.
- **다른 것**:
  - 오류 코드의 값: 여기서는 400–403(`spin`)과 410–413(`backup`), Nav2(Jazzy)에서는 700–703과 710–714. 숫자가 아니라 상수와 견준다.
  - `backup`과 `wait`의 필드 이름: `backup_dist`, `backup_speed`, `wait_duration` (Nav2: `target`, `speed`, `time`). 모든 필드: [메시지](../messages_KO.md#spin--backup--wait).
  - Nav2에서는 복구 동작이 플러그인(`behavior_plugins`)이지만 여기서는 셋이 **고정**이다 (drive_on_heading이나 assisted_teleop은 없다).
  - 충돌 확인에는 local costmap을 받는 생성자와 `footprint`가 둘 다 필요하다. `robot_radius`만 있으면 확인하지 않는다(뒤의 `collision_monitor`는 여전히 막는다).
  - 나아간 양은 TF가 아니라 `odom` 토픽으로 잰다.

## 주의할 점과 한계

- 목표를 시작할 때까지 `odom`을 받지 못했으면 모은 양이 늘지 않아 목표가 **늘 시간 초과로** 끝난다.
- 세 액션은 서로 다른 액션 서버라서, 목표가 동시에 오면 `cmd_vel`을 함께 낼 수 있다. 보통은 bt_navigator만, 한 번에 하나씩 부르므로 문제가 없다.

## 관련 문서

- [nav2 개요](README_KO.md) · [bt_navigator.md](bt_navigator_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md) — collision_monitor · twist_mux

## 소스 위치

- [`include/srf_nav/nodes/behavior_server_node.hpp`](../../include/srf_nav/nodes/behavior_server_node.hpp)
- [`src/nodes/behavior_server_node.cpp`](../../src/nodes/behavior_server_node.cpp)
