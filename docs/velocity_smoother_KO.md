[English](velocity_smoother.md) · 한국어

# velocity_smoother — 가속도 제한 안에서 부드러운 속도 명령

> **요약**: 들어온 속도 명령(`cmd_vel_mux`)을 최고 속도로 자르고, 최대 가속도를 넘지 않게 조금씩 따라가는 값을 정해진 주기로 `cmd_vel_smoothed`에 낸다. 입력이 끊기면 0까지 서서히 줄인다. nav2 `velocity_smoother`의 작은 판이다.

## 언제 쓰나

- 명령이 0에서 최고 속도로 튀어 로봇이 덜컥거리거나 바퀴가 미끄러질 때.
- 명령을 보내던 쪽이 죽으면 로봇이 **스스로 멈추기를** 바랄 때 (`input_timeout`).
- 보통 `twist_mux → velocity_smoother → collision_monitor → 하드웨어` 차례로 놓는다.

## 그림

```mermaid
flowchart LR
    I["cmd_vel_mux<br/>(Twist)"] --> V[velocity_smoother]
    V -- "frequency Hz마다<br/>cmd_vel_smoothed" --> C[collision_monitor]
```

```mermaid
xychart-beta
    title "목표 0.26 m/s, max_linear_accel 0.5 m/s²일 때의 출력"
    x-axis "시간 (s)" [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    y-axis "선속도 (m/s)" 0 --> 0.3
    line [0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.26, 0.26]
```

## 동작

1. **입력**: `cmd_vel_in_topic`에서 `linear.x`, `linear.y`, `linear.z`, `angular.z`를 받아 저마다의 속도 제한(`max_linear_speed`, `max_linear_speed_y`, `max_linear_speed_z`, `max_angular_speed`)으로 자르고 **목표**로 둔다. `angular.x` / `angular.y`는 버린다.
2. **한 번 돌 때** (`frequency` Hz):
   - `dt` = 지난번부터 흐른 시간 (0~0.2 s로 자른다. 처음에는 `1/frequency`).
   - 마지막 입력에서 `input_timeout`초가 지났으면 목표가 0이 된다.
   - 출력 = 지금 출력을 목표 쪽으로 많아야 `max_*_accel × dt`만큼 옮긴 값.
   - 목표가 0이고 출력이 `1e-4`보다 작으면 출력을 정확히 0으로 한다.
   - `cmd_vel_out_topic`에 낸다. **입력이 없어도 매번 낸다** (멈춰 있는 동안에도 0을 계속 보낸다).
3. 감속도 가속과 같은 제한을 쓴다 (감속 제한이 따로 없다).

## 인터페이스

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `cmd_vel_in_topic`의 값 (기본 `cmd_vel_mux`) | `geometry_msgs/Twist` | `QOS_COMMAND` | 처음 명령 |
| 출력 | `cmd_vel_out_topic`의 값 (기본 `cmd_vel_smoothed`) | `geometry_msgs/Twist` | `QOS_CMD_VEL` (0.3 s보다 오래되면 버림) | 부드럽게 한 명령 (`linear.x/y/z`와 `angular.z`) |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `cmd_vel_in_topic` | string | `"cmd_vel_mux"` | | 입력 토픽 (읽기 전용) |
| `cmd_vel_out_topic` | string | `"cmd_vel_smoothed"` | | 출력 토픽 |
| `max_linear_accel` | double | `0.5` | > 0 | 선가속도 제한 (m/s²) |
| `max_angular_accel` | double | `2.0` | > 0 | 각가속도 제한 (rad/s²) |
| `max_linear_speed` | double | `0.26` | > 0 | 선속도 제한 (m/s) |
| `max_angular_speed` | double | `1.82` | > 0 | 각속도 제한 (rad/s) |
| `max_linear_accel_y` · `max_linear_accel_z` | double | 시작할 때의 `max_linear_accel` | > 0 | 옆 / 위아래 가속도 제한 |
| `max_linear_speed_y` · `max_linear_speed_z` | double | 시작할 때의 `max_linear_speed` | > 0 | 옆 / 위아래 속도 제한 |
| `frequency` | double | `50.0` | > 0 | 내는 주기 (Hz. 바꾸면 타이머를 다시 만든다) |
| `input_timeout` | double | `0.5` | > 0 | 이만큼 입력이 없으면 목표가 0이 된다 (s) |
| `enable_cmd_vel` | bool | `true` | | 출력 토픽을 낸다. 끄면 뒤의 노드들이 명령을 받지 못한다 |

기본 속도 제한(0.26 m/s, 1.82 rad/s)은 TurtleBot3 Waffle Pi에 맞춘 것이다(Burger는 0.22 m/s와 2.84 rad/s).

## 예

```cpp
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"

nodes.push_back(std::make_unique<srf_mux::TwistMuxNode>(
    context, "twist_mux", std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_out", std::string("cmd_vel_mux")}}));
nodes.push_back(std::make_unique<srf_nav::VelocitySmootherNode>(
    context, "velocity_smoother",
    std::map<std::string, srf_engine::ParamValue>{
        {"max_linear_speed", 0.5},
        {"max_linear_accel", 1.0},
    }));
```

## ROS 2와 다른 점

- nav2 판에 있는 `OPEN_LOOP`/`CLOSED_LOOP`(odometry 되먹임), 축마다 배열로 주는 파라미터(`max_velocity: [x, y, theta]`), 따로 있는 감속 제한, deadband가 없다. 축 넷을 다룬다: `linear.x/y/z`와 `angular.z`.
- 기본 토픽 이름이 다르다 (nav2: `cmd_vel` → `cmd_vel_smoothed`, SRF: `cmd_vel_mux` → `cmd_vel_smoothed`).

## 주의할 점과 한계

- 축마다 따로 제한하므로, 굽은 길을 달리는 동안 선속도와 각속도의 비율(도는 반지름)이 잠깐 달라질 수 있다.
- 제한은 돌 때마다 읽고 `frequency`를 바꾸면 타이머를 다시 만들므로, 실행 중에 바꾼 것이 바로 듣는다. 입력 토픽만 고정이다(읽기 전용).

## 관련 문서

- [twist_mux](https://github.com/dooboostore-robotics/srf-mux/blob/main/docs/twist_mux_KO.md) · [collision_monitor](collision_monitor_KO.md)

## 소스 위치

- [`include/srf_nav/nodes/velocity_smoother_node.hpp`](../include/srf_nav/nodes/velocity_smoother_node.hpp)
- [`src/nodes/velocity_smoother_node.cpp`](../src/nodes/velocity_smoother_node.cpp)
