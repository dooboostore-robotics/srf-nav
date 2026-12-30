[English](messages.md) · 한국어

# 메시지

이 저장소가 정의하는 메시지 타입은 [`srf_nav/msgs.hpp`](../include/srf_nav/msgs.hpp)에 있다. 이름은 Nav2의 `nav2_msgs`를 따른다. "Nav2에서는" 칸은 ROS 2 Jazzy와 견준 것이다. 여기 없는 타입(`PoseStamped`, `Path` …)은 srf-engine의 것이다. 단위는 m, rad, s이고, 시간은 `Duration`이 아니라 초를 담은 `double`이다.

```mermaid
classDiagram
  class NavigateToPoseGoal {
    PoseStamped pose
    string behavior_tree
  }
  class ComputePathToPoseGoal {
    PoseStamped goal
    PoseStamped start
    string planner_id
    bool use_start
  }
  class ComputePathToPoseResult {
    Path path
    double planning_time
    int error_code
    string error_msg
  }
  class FollowPathGoal {
    Path path
    string controller_id
    string goal_checker_id
  }
  class FollowPathResult {
    int error_code
    string error_msg
  }
  class NavigateToPoseResult {
    int error_code
    string error_msg
  }
  NavigateToPoseGoal ..> ComputePathToPoseGoal : pose가 goal이 된다
  ComputePathToPoseGoal ..> ComputePathToPoseResult : planner_server
  ComputePathToPoseResult ..> FollowPathGoal : path
  FollowPathGoal ..> FollowPathResult : controller_server
  FollowPathResult ..> NavigateToPoseResult : error_code
```

## 네트워크를 건너는 것

| 이름 | App 사이를 오가나? | codec |
|---|---|---|
| `navigate_to_pose` · `navigate_through_poses` · `compute_path_to_pose` · `compute_path_through_poses` | 예 | `register_codecs()`. 바이트는 `tests/test_nav_codecs.cpp`가 고정해 둔다 |
| `backup` · `spin` · 토픽 `speed_limit` | 예 | `register_codecs()` (토픽 종류 63): 통제실이 다른 App 의 로봇을 물러나게 하고 돌리고 속도를 줄인다 |
| `follow_path` · `wait` · `is_path_valid` | **아니오**, `Context` 하나 안에서만 | 없음 |

이 메시지들에는 버전 칸이 없다: 필드를 더하면 그것을 보내거나 받는 App을 모두 다시 빌드한다.

모든 액션 결과에는 `error_code`(`int`, `NONE` = 0)와 `error_msg`(`string`, 한국어)가 있다. 실패한 목표도 액션 상태는 `Succeeded`이므로 `error_code`를 읽는다.

## `navigate_to_pose` · `navigate_through_poses`

| Goal 필드 | 타입 | 뜻 | Nav2에서는 |
|---|---|---|---|
| `pose` (`navigate_to_pose`) | `PoseStamped` | 갈 곳 | 같음 |
| `poses` (`navigate_through_poses`) | `PoseStamped[]` | 차례대로 들를 경유점. 비었으면 `UNKNOWN`으로 거절한다 | 같음 |
| `behavior_tree` | `string` | 무시한다 | 같음 (파일 이름) |

| Feedback 필드 | 타입 | 단위 | 뜻 | Nav2에서는 |
|---|---|---|---|---|
| `current_pose` | `PoseStamped` | m | `global_frame`에서 본 로봇 | 같음 |
| `navigation_time` | `double` | s | 목표를 시작한 뒤로 흐른 시간 | `Duration` |
| `distance_remaining` | `double` | m | (마지막) 목표까지의 **직선 거리** | 경로의 길이 |
| `number_of_recoveries` | `int` | — | `navigate_through_poses`에서는 늘 0 | 같음 |
| `current_waypoint` | `uint32` | — | `navigate_through_poses`만: 지금 가고 있는 경유점의 번호 | `number_of_poses_remaining` |

| 결과 코드 | 값 | 뜻 |
|---|---|---|
| `UNKNOWN` | 9000 | 서버가 답하지 않음. `navigate_through_poses`에서는 계획 실패도 |
| `FAILED_TO_LOAD_BEHAVIOR_TREE` · `TF_ERROR` · `TIMEOUT` | 9001 · 9002 · 9003 | 정의만 있고 지금은 보내지 않는다 |

`navigate_to_pose`의 계획 실패는 planner의 코드(2xx)로, 따라가기 실패는 controller의 코드(1xx)로 그대로 전한다. Nav2의 이 두 액션에는 `NONE`만 있다.

## `compute_path_to_pose` · `compute_path_through_poses`

| Goal 필드 | 타입 | 기본값 | 뜻 | Nav2에서는 |
|---|---|---|---|---|
| `goal` (`…_to_pose`) | `PoseStamped` | — | 경로의 끝 | 같음 |
| `goals` (`…_through_poses`) | `PoseStamped[]` | — | 차례대로 들를 경유점 | 같음 |
| `start` | `PoseStamped` | — | `use_start`일 때만 쓴다 | 같음 |
| `planner_id` | `string` | 빈 글 | `planner_plugins`의 id. 비었으면 이름순으로 첫째 | 같음 |
| `use_start` | `bool` | `false` | `false`: 로봇 자리에서 시작 | 같음 |

Feedback 필드는 없다.

| 결과 필드 | 타입 | 단위 | 뜻 | Nav2에서는 |
|---|---|---|---|---|
| `path` | `Path` | m | costmap의 프레임 기준 | 같음 |
| `planning_time` | `double` | s | 계획에 걸린 시간 | `Duration` |

| 코드 | 값 | 코드 | 값 |
|---|---|---|---|
| `UNKNOWN` (아직 지도가 없을 때도) | 200 | `START_OCCUPIED` | 205 |
| `INVALID_PLANNER` | 201 | `GOAL_OCCUPIED` | 206 |
| `TF_ERROR` | 202 | `TIMEOUT` | 207 |
| `START_OUTSIDE_MAP` | 203 | `NO_VALID_PATH` | 208 |
| `GOAL_OUTSIDE_MAP` | 204 | | |

두 액션이 같은 값을 쓴다. Nav2의 `compute_path_through_poses`에는 자기 값 300–309가 따로 있다.

## `follow_path`

| 부분 | 필드 | 타입 | 단위 | 뜻 | Nav2에서는 |
|---|---|---|---|---|---|
| Goal | `path` | `Path` | m | 따라갈 경로 | 같음 |
| Goal | `controller_id` | `string` | — | `controller_plugins`의 id. 비었으면 목록의 첫째 | 같음 |
| Goal | `goal_checker_id` | `string` | — | 무시한다 | 같음. Nav2에는 `progress_checker_id`도 있다 |
| Feedback | `distance_to_goal` | `double` | m | 경로 끝까지의 직선 거리 | `float32` |
| Feedback | `speed` | `double` | m/s | 내보낸 `linear.x` | `float32` |

| 코드 | 값 | 언제 |
|---|---|---|
| `UNKNOWN` | 100 | controller_server가 답하지 않았다 (bt_navigator가 넣는다) |
| `INVALID_CONTROLLER` | 101 | 그 id의 플러그인이 없다 |
| `TF_ERROR` | 102 | 경로의 프레임, 로봇 자세, local costmap 가운데 없는 것이 있다 |
| `INVALID_PATH` | 103 | 빈 경로 |
| `PATIENCE_EXCEEDED` | 104 | `failure_tolerance` 동안 쓸 수 있는 명령이 없었다 |
| `FAILED_TO_MAKE_PROGRESS` | 105 | progress checker가 포기했다 |
| `NO_VALID_CONTROL` | 106 | 플러그인이 속도를 찾지 못했다 |

## `spin` · `backup` · `wait`

| 액션 | Goal 필드 | 타입 | 기본값 | 단위 | Nav2에서는 |
|---|---|---|---|---|---|
| `spin` | `target_yaw` | `double` | π | rad | 같음 |
| `backup` | `backup_dist` | `double` | 0.3 | m | `target` (`Point`) |
| `backup` | `backup_speed` | `double` | 0.1 | m/s | `speed` |
| `spin`, `backup` | `time_allowance` | `double` | 10 | s | `Duration` |
| `wait` | `wait_duration` | `double` | 1 | s | `time` (`Duration`) |

| 액션 | Feedback | 코드 | Nav2에서는 |
|---|---|---|---|
| `spin` | `angular_distance_traveled` (rad), `total_elapsed_time` (s) | `UNKNOWN` 400 · `TF_ERROR` 401 · `TIMEOUT` 402 · `COLLISION_AHEAD` 403 | 700 · 702 · 701 · 703 |
| `backup` | `distance_traveled` (m), `total_elapsed_time` (s) | `UNKNOWN` 410 · `TF_ERROR` 411 · `TIMEOUT` 412 · `COLLISION` 413 | 710 · 712 · 711 · 714 (`COLLISION_AHEAD`) |
| `wait` | `time_left` (s) | `UNKNOWN` 420 | — |

Nav2에서는 `total_elapsed_time`이 결과에 있다.

## 서비스 `is_path_valid`

| 부분 | 필드 | 타입 | 뜻 | Nav2에서는 |
|---|---|---|---|---|
| 요청 | `path` | `Path` | global costmap의 프레임 기준 경로 | 같음 |
| 요청 | `waypoints` | `PoseStamped[]` | 경로 중간의 목표들. 그 옆의 부풀린 비용은 막힌 것으로 치지 않는다 | — |
| 응답 | `is_valid` | `bool` | 로봇 자리부터 막힌 점이 없다 | 같음 |
| 응답 | `invalid_pose_indices` | `int32[]` | `path`의 어느 점들이 막혔나 | 같음 |

무엇을 막힌 것으로 치는지: [planner_server](nav2/planner_server_KO.md#서비스).

## 토픽 `speed_limit` — `SpeedLimit`

| 필드 | 타입 | 기본값 | 뜻 | Nav2에서는 |
|---|---|---|---|---|
| `header` | `Header` | — | 시각과 프레임 | 같음 |
| `percentage` | `bool` | `false` | `true`: `speed_limit`이 퍼센트다 | 같음 |
| `speed_limit` | `double` | 0 | m/s 또는 %. 0 = 제한 없음 | 같음 |

costmap의 `speed_filter`는 늘 m/s로 보낸다. 퍼센트는 최고 속도가 아니라 플러그인이 계산한 속도에 곱한다.

지도 서비스(`LoadMap`, `SaveMap` …)는 [srf-map](https://github.com/dooboostore-robotics/srf-map)에 있다.
