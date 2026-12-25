[English](architecture.md) · 한국어

# 구조

> **요약**: 주행하는 방법 둘과 그 둘레의 노드들이다. **Nav2식 묶음**은 노드 클래스 다섯이 액션으로 이야기하고 costmap 둘을 C++ 참조로 함께 쓴다. **`navigator`** 는 같은 일을 노드 하나에서, 라이다 없이 한다. 어느 쪽이든 뒤에서 `velocity_smoother`와 `collision_monitor`가 모든 속도 명령을 확인한다. 토픽과 목표 하나가 가는 차례는 [nav2 개요](nav2/README_KO.md)에 있다.

## 부품

```mermaid
flowchart LR
    FE["frontier_explorer"] -- "navigate_to_pose" --> BT
    subgraph S["Nav2식 묶음"]
        BT["bt_navigator"] --> PS["planner_server"]
        BT --> CS["controller_server"]
        BT --> BS["behavior_server"]
        GC["global costmap"] -. "바로 읽는다" .-> PS
        LC["local costmap"] -. "바로 읽는다" .-> CS
        LC -. "선택" .-> BS
    end
    N["navigator<br/>(묶음 대신)"]
    CS & BS & N -- "cmd_vel_nav" --> V["twist_mux (srf-mux)<br/>velocity_smoother<br/>collision_monitor"] -- "cmd_vel" --> W["바퀴"]
```

| 부품 | 코드 | 하는 일 |
|---|---|---|
| `bt_navigator` | `nodes/bt_navigator_node` | 목표 하나를 지휘한다: 계획, 따라가기, 다시 계획, 복구. 차례는 behavior tree 파일이 아니라 C++ 코드다 |
| `planner_server` | `nodes/planner_server_node`, `planners/` | planner 플러그인으로 global costmap 위에 경로를 만든다 |
| `controller_server` | `nodes/controller_server_node`, `controllers/` | controller 플러그인으로 local costmap 위에서 속도를 만든다. "도착"과 "막힘"을 정한다 |
| `behavior_server` | `nodes/behavior_server_node` | `spin`, `backup`, `wait` |
| costmap | `nodes/costmap_node`, `costmap/` | 지도, 센서, 구역, 부풀리기를 비용 격자 하나로. 같은 클래스를 두 번 쓴다 |
| `navigator` | `nodes/navigator_node` | 노드 하나에서 A\*와 경로 따라가기, 지도만 본다 |
| `velocity_smoother` | `nodes/velocity_smoother_node` | 속도와 가속도 제한 |
| `collision_monitor` | `nodes/collision_monitor_node` | 라이다로 하는 마지막 확인 |
| `frontier_explorer` | `nodes/frontier_explorer_node` | 아는 지도의 가장자리로 목표를 보낸다 |
| codec | `codecs` | App 사이를 오가는 액션의 바이트 모양 ([메시지](messages_KO.md)) |
| 뷰어 패널 | `viz/` | `core/`를 Qt, 웹, 터미널 패널이 함께 쓴다 |

플러그인은 서버에 넘겨준 등록부(`builtin_planners()`, `builtin_controllers()`)에서 이름으로 찾는다. `.so`에서 불러오는 것은 없다.

## 스레드

노드 하나의 구독과 타이머는 srf-engine의 executor 위에서 하나씩 차례로 돈다. 액션은 자기 서버의 스레드에서, 한 번에 목표 하나씩 돈다:

| 노드 | 액션 스레드 | 메모 |
|---|---|---|
| `bt_navigator` | 2 | mutex로 두 목표 가운데 하나만 돈다 |
| `planner_server` | 2 | 액션마다 하나 |
| `controller_server` | 1 | 속도를 계산한다. 타이머(`controller_frequency`)는 깨우기만 한다 |
| `behavior_server` | 3 | 동작마다 하나 |
| `frontier_explorer` | 1 | 탐사 전체가 목표 하나다 |
| `navigator`, `velocity_smoother`, `collision_monitor`, costmap | 0 | 타이머와 구독뿐 |

- costmap은 다시 만들 때마다 새 격자를 만들고 포인터를 바꿔 끼운다. 그래서 `costmap()`이 돌려준 격자는 그대로 남는다.
- 서버들은 costmap 노드의 참조를 갖는다. costmap을 가장 먼저 만들고 가장 나중에 없앤다.
- 프로세스 안에서 부른 서비스(`is_path_valid`, `list_plugins`)는 부른 쪽의 스레드에서 돈다.

## 흐름

보통의 차례는 [nav2 개요](nav2/README_KO.md#navigate_to_pose-하나가-가는-차례)에 있다. 다음은 순조롭게 끝나지 않을 때다(`navigate_to_pose`):

```mermaid
sequenceDiagram
    participant C as 부르는 쪽
    participant BT as bt_navigator
    participant CS as controller_server
    participant BS as behavior_server
    C->>BT: 목표 1
    BT->>CS: follow_path
    alt 부딪히지 않는 속도가 없다
        CS-->>BT: NO_VALID_CONTROL, cmd_vel 0
        BT->>BS: spin, backup, wait
        BT->>CS: 새 경로, follow_path
    else 복구를 다 썼다
        BT-->>C: controller의 error_code
    else 새 목표가 온다
        C->>BT: 목표 2
        BT-->>C: 목표 1은 NONE으로 끝난다,<br/>"새 경로로 바뀌었다"
        BT->>CS: 목표 2의 follow_path
        Note over CS: 달리는 채로 이어받는다, 멈추지 않는다
    else 취소
        C->>BT: 취소
        BT->>CS: 취소
        Note over CS: cmd_vel 0
        BT-->>C: Canceled
    end
```

실패한 목표도 액션 상태는 `Succeeded`로 끝난다: `error_code`를 읽는다([bt_navigator](nav2/bt_navigator_KO.md#액션-서버)).

## 상태

`controller_server`의 `follow_path` 목표 하나:

```mermaid
stateDiagram-v2
    state "기다림" as Waiting
    state "따라감" as Following
    state "서 있음" as Standing
    state "방향 맞춤" as Turning
    state "도착" as Arrived
    state "실패" as Failed
    [*] --> Waiting: 목표
    Waiting --> Following: costmap과 로봇 자세가 있다
    Waiting --> Failed: startup_wait가 지났다
    Following --> Standing: NO_VALID_CONTROL,<br/>failure_tolerance가 0이 아니다
    Standing --> Following: 갈 수 있는 속도를 찾았다
    Standing --> Failed: failure_tolerance가 지났다
    Following --> Turning: 자리에 닿았다
    Turning --> Arrived: 방향이 맞았다
    Following --> Failed: 플러그인 오류 또는 나아가지 못함
    Turning --> Failed: 나아가지 못함
    Arrived --> [*]
    Failed --> [*]
```

취소나 더 새로운 경로는 어느 상태에서든 목표를 끝낸다. 취소와 실패는 `cmd_vel` 0을 보낸다. 새 경로일 때는 로봇이 계속 달리므로 보내지 않는다. 목표 전체의 상태는 [bt_navigator](nav2/bt_navigator_KO.md#그림)에, 가벼운 노드의 상태는 [navigator](navigator_KO.md#그림)에 있다.

## 메시지

액션, 서비스, 토픽의 타입은 `srf_nav/msgs.hpp`에 있다: [메시지](messages_KO.md).
