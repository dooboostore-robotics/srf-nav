[English](bt_navigator.md) · 한국어

# bt_navigator — 내비게이션의 지휘자

> **요약**: `navigate_to_pose`와 `navigate_through_poses` 액션을 맡는다. planner_server에 경로를 묻고, controller_server가 따라가게 하고, 실패하면 behavior_server로 복구한 뒤 다시 계획한다.

## 언제 쓰나

- "이 좌표로 가"만 보내고 **계획, 따라가기, 다시 계획, 복구를 저절로** 하게 하고 싶을 때.
- 경유점 여럿을 **이어진 경로 하나로** 지나가고 싶을 때 (`navigate_through_poses`).

## 그림

`navigate_to_pose`의 상태 흐름 (ROS 2 Nav2의 기본 BT `navigate_to_pose_w_replanning_and_recovery`를 코드로 옮긴 것).

```mermaid
stateDiagram-v2
  state "계획" as Planning
  state "따라감" as Following
  state "도착" as Reached
  state "복구" as Recovering
  state "다시 계획" as Replan
  state "실패" as Fail
  state "취소됨" as Canceled
  state "새 목표에 넘김" as Preempted
  [*] --> Planning: 목표를 받음
  Planning --> Fail: 계획 실패<br/>(planner의 error_code 그대로)
  Planning --> Following: follow_path를 보냄
  Following --> Following: replanning_period마다<br/>다시 계획 성공 → 새 follow_path
  Following --> Reached: controller 결과 NONE
  Following --> Recovering: controller 실패<br/>&& 복구 횟수 < number_of_recoveries
  Following --> Fail: controller 실패<br/>&& 복구를 다 씀
  Recovering --> Replan: spin → backup → wait
  Replan --> Following: 다시 계획 성공
  Replan --> Fail: 다시 계획 실패
  Following --> Canceled: 취소 요청
  Following --> Preempted: 새 목표가 옴
  Reached --> [*]
  Fail --> [*]
  Canceled --> [*]
  Preempted --> [*]
```

## 동작

### navigate_to_pose

1. **시작**: `execute_mutex_`가 두 액션이 동시에 돌지 않게 하고, `preempt_`와 취소 표시를 지운다. **가장 새 목표가 이긴다**: 뒤에 더 새로운 목표가 기다리고 있는 목표는 바로 바뀌고, 앞 목표의 따라가기는 새 목표가 이어받을 때까지 계속 돈다(새 목표가 경로를 보내지 않고 끝나면 취소한다).
2. **첫 계획**: `compute_path_to_pose`에 `goal`만 보낸다(`use_start=false` → planner가 로봇 TF에서 시작점을 고른다). 결과를 30초까지 기다린다. 실패하면 `goal_status="plan failed"`를 내고 planner의 `error_code`를 그대로 돌려준다.
3. **따라가기**: 경로를 `follow_path`로 보내고 `goal_status="following"`으로 둔다.
4. **10 ms마다 되풀이**:
   - 취소 요청이 왔다 → 따라가기 목표를 취소하고 `"canceled"`, `error_code=NONE`, `error_msg="취소"`로 끝낸다.
   - 더 새로운 목표가 왔거나 기다린다 → 따라가기 목표는 그대로 두고 `error_msg="새 경로로 바뀌었다"`로 끝낸다(다음 목표가 새 경로를 보내면 controller가 스스로 넘어간다).
   - 따라가기 목표가 끝났으면 결과를 본다.
     - `NONE`이고 "새 경로로 바뀌었다"가 아니다 → **도착**. 빈 `plan`과 `"reached"`를 낸다.
     - 실패했고 복구가 남았다 → **복구**하고 바로 다시 계획한다.
     - 복구를 다 썼다 → 빈 `plan`, `"failed"`, 그리고 controller의 `error_code`를 돌려준다.
   - `replanning_period`가 지났으면 다시 계획한다. 성공하면 새 `follow_path`를 보낸다(앞의 따라가기는 controller에서 "새 경로로 바뀌었다"로 끝난다). 실패하면 **지금 경로를 계속 따라간다**(따라가기가 이미 끝났으면 계획 실패로 끝낸다).
   - feedback을 낸다.
5. **복구 (`recover`)**: `goal_status="recovering"`으로 두고 차례대로:
   - `spin` — `target_yaw=π`, `time_allowance=5 s` (결과를 10초까지 기다린다)
   - `backup` — `backup_dist=0.5 m`, `backup_speed=0.1 m/s`, `time_allowance=5 s` (`recovery_backup=false`면 건너뛴다)
   - `wait` — `1 s`
   어느 단계가 실패해도 로그만 남기고 다음으로 넘어간다.

### navigate_through_poses

1. 로봇의 TF 자세에서 시작해 **경유점마다 `compute_path_to_pose`(use_start=true)를 불러** 구간 경로를 얻고 이어 붙인다(겹치는 이음점은 하나만 남긴다). 하나라도 실패하면 `"plan failed"`.
2. 붙인 경로를 `plan` 토픽(latched)에 내고 `follow_path` 하나로 보낸다.
3. 로봇이 지금 경유점의 **0.25 m 안에** 들어오면 `current_waypoint`를 하나 올린다(feedback용).
4. `replan_through_poses=true`(기본 꺼짐)면 `replanning_period`마다 경로가 아직 비었는지 planner_server에 묻는다([`is_path_valid`](planner_server_KO.md)). 비어 있는 동안은 아무것도 바뀌지 않는다. 막히면 이미 지난 경유점을 빼고(Nav2의 `RemovePassedGoals`) 나머지를 로봇 자리에서 다시 계획한다: 성공하면 새 `follow_path`를 보낸다. 지나갈 길이 없거나 경유점 자체가 막혔으면 따라가기를 취소하고(로봇이 멈춘다) 계획 실패로 끝낸다. 기다렸다가 다시 부탁할지는 부르는 쪽이 정한다.
5. 따라가기가 `NONE`으로 끝나면 `"reached"`, 아니면 `"failed"`. **복구는 없다.**

## 인터페이스

### 액션 (서버)

| 이름 | 타입 | 목표를 받는 법 |
|---|---|---|
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | 늘 받는다. 받으면 가고 있던 목표에 물러나라고 알린다 (`preempt_`) |
| `navigate_through_poses` | `nav2_msgs/NavigateThroughPoses` | 위와 같다 (두 액션은 서로를 밀어낸다) |

| Goal 필드 | 쓰임 |
|---|---|
| `pose` / `poses` | 목표 (PoseStamped, 보통 `map` 프레임) |
| `behavior_tree` | **무시한다** |

| Feedback 필드 | 값 |
|---|---|
| `current_pose` | `global_frame → robot_base_frame` TF |
| `distance_remaining` | 목표까지의 **직선 거리** (경로 길이가 아니다) |
| `navigation_time` | 목표를 시작한 뒤로 흐른 초 |
| `number_of_recoveries` | 지금까지의 복구 횟수 (`through_poses`에서는 늘 0) |
| `current_waypoint` | (`through_poses`만) 지금 가고 있는 경유점의 번호 |

| 끝난 모습 | 액션 상태 | `error_code` | `error_msg` |
|---|---|---|---|
| 도착 | Succeeded | `NONE`(0) | 빈 글 |
| 취소 | Canceled | `NONE`(0) | `"취소"` |
| 새 목표에 넘김 | Succeeded | `NONE`(0) | `"새 경로로 바뀌었다"` |
| 계획 실패 (`navigate_to_pose`) | Succeeded | planner의 코드 (`2xx`) | planner의 글 |
| 계획 실패 (`navigate_through_poses`) | Succeeded | `UNKNOWN`(9000) | `"경로 계획 실패"`. planner가 말한 까닭은 로그에 있다 |
| 따라가기 실패 | Succeeded | controller의 코드 (`1xx`) | controller의 글 |
| 서버에 닿지 못함 등 | Succeeded | `UNKNOWN`(9000) | 예외의 글 |

> 실패해도 액션 상태는 `Succeeded`다. **늘 `error_code`를 확인한다.**

### 액션 (부르는 쪽으로)

`compute_path_to_pose`, `follow_path`, `spin`, `backup`, `wait`

### 토픽

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 출력 | `goal_status` (파라미터) | `std_msgs/String` | `QOS_LATCHED` | `planning` (through만) · `following` · `recovering` · `reached` · `failed` · `plan failed` · `canceled`. 같은 글은 다시 내지 않는다 |
| 출력 | `plan` | `nav_msgs/Path` | `QOS_LATCHED` | `navigate_through_poses`의 붙인 경로, 그리고 **빈 경로**(화면을 지운다): `navigate_to_pose`는 도착했을 때와 복구를 다 썼을 때. `navigate_through_poses`는 따라가기 실패, 취소, 다시 계획하다 지나갈 길이 없을 때도 |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` | | 로봇 자세 |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `replanning_period` | double | `1.0` | > 0 | 달리는 동안 다시 계획하는 간격 (s) |
| `replan_through_poses` | bool | `false` | | `navigate_through_poses`가 경로가 막히면 다시 계획한다 (같은 `Context`에 planner_server가 필요하다. `is_path_valid`를 부를 수 없으면 경로가 빈 것으로 보고 경고를 남긴다) |
| `number_of_recoveries` | int | `3` | ≥ 0 | 따라가기 실패 때 복구하는 최대 횟수 |
| `recovery_backup` | bool | `true` | | 복구에 뒤로 가기를 넣을지 |
| `global_frame` | string | `"map"` | | 로봇 자세와 빈 경로의 프레임 |
| `robot_base_frame` | string | `"base_footprint"` | | 로봇 프레임 |
| `status_topic` | string | `"goal_status"` | | 상태 글 토픽 |
| `enable_goal_status` · `enable_plan` | bool | `true` | | 그 토픽을 낸다 |

## 예

```cpp
#include "srf_nav/nodes/bt_navigator_node.hpp"

auto bt = std::make_unique<srf_nav::BtNavigatorNode>(
    context, "bt_navigator",
    std::map<std::string, srf_engine::ParamValue>{
        {"replanning_period", 1.0},
        {"number_of_recoveries", std::int64_t{3}},
        {"recovery_backup", true}});
```

planner_server, controller_server, behavior_server가 같은 `Context`에 있어야 한다 ([전체 묶음 예](README_KO.md#예-전체-묶음)).

## ROS 2 Nav2와 견주면

- **같은 것**: 액션 이름, goal과 결과의 필드, 기본 BT의 "주기적으로 다시 계획 + 실패하면 복구하고 다시 계획" 흐름.
- **다른 것**:
  - 목표의 높이: `navigate_to_pose`는 목표의 z를 planner에 넘기고, planner는 로봇 TF의 높이에서 시작한다 ([planner_server](planner_server_KO.md)의 `keep_altitude` 참고).
  - BT XML을 읽지 않는다. 흐름은 코드에 고정되어 있고 `behavior_tree`는 무시한다.
  - 복구는 **spin → backup → wait를 한꺼번에** 돈다 (Nav2의 기본 BT는 복구마다 하나씩 돌아가며 하고 costmap 지우기도 들어 있다).
  - `distance_remaining`은 경로 길이가 아니라 직선 거리다.
  - 실패의 액션 상태가 `Aborted`가 아니라 `Succeeded`다.
  - feedback에 `estimated_time_remaining`이 없고, `navigate_through_poses`는 `number_of_poses_remaining` 대신 `current_waypoint`를 준다. 코드 9000–9003은 우리 것이다: Nav2(Jazzy)는 여기에 `NONE`만 정의한다.
  - `navigate_through_poses`는 `replan_through_poses=true`일 때만 다시 계획하고 복구가 없다. Nav2의 `navigate_through_poses_w_replanning_and_recovery`처럼, 돌 때마다가 아니라 경로를 더 쓸 수 없을 때 다시 계획한다.

## 주의할 점과 한계

- 복구의 뒤로 가기는 `time_allowance=5 s`로 0.1 m/s에 0.5 m를 부탁하므로, 실제로는 **5초쯤 뒤로 가다 시간 초과로 끝날 때**가 많다(결과를 무시하므로 흐름에는 영향이 없다).
- 다른 누가 `follow_path`를 직접 보내 controller의 목표를 가로채면, bt_navigator는 그 결과("새 경로로 바뀌었다")를 보고 그냥 계속 기다린다(`navigate_through_poses`는 `goal_status="failed"`와 `error_code=NONE`으로 끝난다). nav2를 쓰는 동안에는 bt_navigator만 `follow_path`를 보내야 한다.
- `navigate_through_poses`는 시작 자세를 z = 0으로 만들고 경유점을 xy 거리로만 세므로, 높이가 있는 목표에는 맞지 않는다.
- 로봇 TF(`global_frame → robot_base_frame`)가 없으면 `through_poses`는 계획에 실패하고 `to_pose`의 feedback에는 빈 자세가 들어간다.

## 관련 문서

- [nav2 개요](README_KO.md) · [planner_server](planner_server_KO.md) · [controller_server](controller_server_KO.md) · [behavior_server](behavior_server_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_nav/nodes/bt_navigator_node.hpp`](../../include/srf_nav/nodes/bt_navigator_node.hpp)
- [`src/nodes/bt_navigator_node.cpp`](../../src/nodes/bt_navigator_node.cpp)
