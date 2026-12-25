[English](controllers.md) · 한국어

# 지역 controller 플러그인 — RPP, DWB, MPPI, Rotation Shim

> **요약**: controller_server가 돌 때마다 부르는, "지금 자세, 속도, 경로, local costmap → 속도(선속도 x, 각속도, 때로는 선속도 y)"를 계산하는 넷과, 내 것을 만드는 법.

## 어느 것을 쓰나

| 플러그인 이름 (`<id>.plugin`) | 방법 | 이럴 때 |
|---|---|---|
| `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` | 경로 앞쪽의 한 점(carrot)을 향해 호를 그린다 | **기본.** 차동 구동 로봇이 계획한 경로를 부드럽게 따라가기만 하면 될 때. 가볍고 움직임을 짐작하기 쉽다 |
| `dwb_core::DWBLocalPlanner` | 갈 수 있는 (v, w)를 격자로 뽑아 하나씩 굴려 보고 점수가 가장 낮은 것을 고른다 | 경로에서 조금 벗어나더라도 **장애물을 비켜 가야** 할 때 |
| `nav2_mppi_controller::MPPIController` | 잡음을 넣은 명령 묶음을 많이 굴려 보고 가중 평균을 낸다 | 좁은 곳이나 움직이는 장애물 둘레에서 **부드럽게, 앞을 내다보며** 움직여야 할 때 (계산이 많다) |
| `nav2_rotation_shim_controller::RotationShimController` | 방향 차이가 크면 먼저 제자리에서 돌고, 아니면 다른 controller에 넘긴다 | 경로의 첫 방향이 로봇의 방향과 많이 다를 때 **크고 이상한 원을 그리지 않게** (RPP/DWB 앞에 둔다) |

```mermaid
flowchart TD
  Q1{"경로를 그대로 따라가기만 하면 되나?"} -- 예 --> RPP["RPP"]
  Q1 -- "아니오, 장애물을 피해야 한다" --> Q2{"계산할 여유가 있나?"}
  Q2 -- 예 --> MPPI["MPPI"]
  Q2 -- 아니오 --> DWB["DWB"]
  RPP & DWB & MPPI --> Q3{"출발할 때 먼저<br/>제자리에서 돌아야 하나?"}
  Q3 -- 예 --> SHIM["Rotation Shim<br/>primary_controller = 위에서 고른 것"]
```

모든 플러그인 파라미터는 controller_server 노드에 **`<id>.<이름>`** 으로 선언된다 (예: `FollowPath.desired_linear_vel`).

## 함께 지키는 약속

```cpp
// from srf_nav/controllers/controller.hpp, shortened
class NavControllerPlugin {
  virtual void configure(srf_engine::Node& node, const std::string& name);   // declare parameters
  virtual srf_nav::Velocity compute_velocity_commands(const srf_nav::Pose2& pose, const srf_nav::Velocity& velocity,
                                                      const std::vector<srf_nav::Pose2>& path,
                                                      const srf_nav::Costmap& costmap, double dt) = 0;
  const std::vector<srf_nav::Pose2>& local_plan() const;   // published on the local_plan topic
  virtual std::string type() const = 0;
  virtual std::string description() const;       // one line for list_plugins (default: type())
};
```

- `pose`와 `path`는 **local costmap의 프레임**(보통 `odom`) 기준이고, `velocity`는 `odom` 토픽의 속도, `dt` = `1/controller_frequency`다.
- 움직일 수 없으면 `ControllerError(FollowPathResult::NO_VALID_CONTROL, "…")`를 던진다 → 그 목표가 바로, 또는 `failure_tolerance` 뒤에 실패한다 ([controller_server](controller_server_KO.md#파라미터)).
- 도착 확인, 마지막 돌기, 속도 제한, 나아가는지 확인은 [controller_server](controller_server_KO.md)가 하므로, 플러그인은 "지금 낼 속도"만 계산하면 된다.

## Regulated Pure Pursuit (RPP)

```mermaid
flowchart TD
  A["경로에서 가장 가까운 점을 찾음"] --> C["lookahead 이상 떨어진 첫 점 = carrot<br/>(use_velocity_scaled_lookahead_dist이면<br/>|v|·lookahead_time을 min~max로 자른 거리)"]
  C --> B{"carrot = 경로의 끝이고<br/>goal_dist_tol보다 가까운가?<br/>(use_rotate_to_heading)"}
  B -- 예 --> B1["v=0, 목표 yaw로 돈다"]
  B -- 아니오 --> D{"carrot 쪽 각도 > rotate_to_heading_min_angle?<br/>(use_rotate_to_heading)"}
  D -- 예 --> D1["v=0, 제자리에서 돈다<br/>(각가속도와 멈출 수 있는 속도로 제한)"]
  D -- 아니오 --> E["곡률 κ = 2y / L²"]
  E --> F["급한 굽이에서 느리게: 반지름 < min_radius이면<br/>v ∝ 반지름 (적어도 min_speed)"]
  F --> G["다가갈 때 느리게: 남은 경로 길이 < approach_dist이면<br/>v ∝ 남은 길이 (적어도 min_approach)"]
  G --> H["w = v·κ"]
  H --> I{"use_collision_detection:<br/>내다본 호가 253 이상인 칸에 닿나?"}
  I -- 예 --> X["NO_VALID_CONTROL"]
  I -- 아니오 --> OUT["(v, w)"]
```

| 파라미터 (`<id>.` 뒤) | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `desired_linear_vel` | double | `0.22` | 목표 선속도 (m/s) |
| `lookahead_dist` | double | `0.6` | 고정된 lookahead (m) |
| `min_lookahead_dist` · `max_lookahead_dist` | double | `0.3` · `0.9` | 속도에 따라 바뀌는 lookahead의 범위 |
| `lookahead_time` | double | `1.5` | 속도에 따른 lookahead = \|v\|·이 값 |
| `use_velocity_scaled_lookahead_dist` | bool | `false` | 속도에 따른 lookahead를 쓴다 |
| `use_rotate_to_heading` | bool | `true` | carrot 쪽 방향 차이가 크면 제자리에서 돈다 |
| `allow_reversing` | bool | `false` | carrot이 뒤에 있으면 뒤로 간다. carrot은 경로의 첫 꺾임(cusp)을 넘어가지 않는다. `use_rotate_to_heading=false`가 필요하다 (아니면 경고를 내고 뒤로 가기를 끈다) |
| `rotate_to_heading_angular_vel` | double | `1.8` | 제자리 돌기의 최대 각속도 (rad/s) |
| `rotate_to_heading_min_angle` | double | `0.785` | 이 각도를 넘으면 제자리에서 돈다 (rad) |
| `max_angular_accel` | double | `3.2` | 제자리 돌기의 각가속도 제한 (rad/s²) |
| `use_regulated_linear_velocity_scaling` | bool | `true` | 급한 굽이에서 느리게 |
| `regulated_linear_scaling_min_radius` | double | `0.9` | 이 반지름보다 작으면 느리게 (m) |
| `regulated_linear_scaling_min_speed` | double | `0.05` | 급한 굽이에서의 최소 속도 |
| `approach_velocity_scaling_dist` | double | `0.6` | 다가갈 때 느려지기 시작하는 거리 (m, 경로 길이) |
| `min_approach_linear_velocity` | double | `0.05` | 다가갈 때의 최소 속도 |
| `use_collision_detection` | bool | `true` | 내다본 호를 따라 충돌을 확인한다. `footprint`가 있으면 제자리에서 도는 동안에도 |
| `max_allowed_time_to_collision_up_to_carrot` | double | `1.0` | 충돌을 내다보는 시간 (s) |
| `goal_dist_tol` | double | `0.2` | carrot이 이보다 가까우면 (목표 yaw로) 돌기만 한다, Nav2와 같다 |

숫자 파라미터는 모두 > 0이어야 한다.

## DWB (Dynamic Window)

1. 끝점이 `xy_goal_tolerance` 안이면 목표 yaw 쪽으로 돌기만 한다.
2. 경로를 로봇 둘레 `prune_distance` 안으로 잘라(지역 경로) 그 끝을 지역 목표로 쓴다.
3. **뽑기**: 지금 속도에서 한 주기 안에 닿을 수 있는 범위(가속 · 감속 제한)를 최고 속도로 자르고, 거기서 `vx_samples × vtheta_samples`개의 (v, w) 쌍을 고른다.
4. (v, w)마다 0.1 s 걸음으로 `sim_time` 동안 굴려 본다. 한 점이라도 253 이상인 칸에 놓이면 버린다.
5. 점수(낮을수록 좋다) = `BaseObstacle.scale`·모은 비용 + `PathDist.scale`·(끝점 ↔ 지역 경로 거리) + `GoalDist.scale`·(끝점 ↔ 지역 목표 거리) + `PathAlign.scale`·(끝에서 `forward_point_distance` 앞의 점 ↔ 경로 거리) + `GoalAlign.scale`·(그 점 ↔ 지역 목표 거리). 거리는 칸 단위다. 끝점 가까이(`forward_point_distance` 안)에서는 Align 항을 뺀다.
6. 모두 막혔으면 `NO_VALID_CONTROL`.

| 파라미터 (`<id>.` 뒤) | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `min_vel_x` · `max_vel_x` | double | `0.0` · `0.22` | ≥0 · >0 |
| `max_vel_theta` | double | `1.0` | > 0 |
| `acc_lim_x` · `acc_lim_theta` | double | `2.5` · `3.2` | > 0 |
| `decel_lim_x` · `decel_lim_theta` | double | `-2.5` · `-3.2` | < 0 |
| `vx_samples` · `vtheta_samples` | int | `6` · `15` | > 0 |
| `sim_time` | double | `1.7` | > 0 |
| `prune_distance` | double | `1.0` | > 0 |
| `xy_goal_tolerance` | double | `0.2` | > 0 |
| `BaseObstacle.scale` | double | `0.02` | ≥ 0 |
| `PathDist.scale` · `GoalDist.scale` | double | `32.0` · `24.0` | ≥ 0 |
| `PathAlign.scale` · `GoalAlign.scale` | double | `32.0` · `24.0` | ≥ 0 |
| `PathAlign.forward_point_distance` · `GoalAlign.forward_point_distance` | double | `0.325` · `0.325` | ≥ 0 |
| `RotateToGoal.scale` | double | `32.0` | ≥ 0 — **선언만 있고 쓰지 않는다** |
| `min_vel_y` · `max_vel_y` | double | `0.0` · `0.0` | max > min이면 옆 속도도 뽑는다 |
| `acc_lim_y` · `decel_lim_y` | double | `2.5` · `-2.5` | > 0 · < 0 |
| `vy_samples` | int | `5` | > 0 |

## MPPI

```mermaid
flowchart LR
  A["앞의 명령 묶음<br/>(길이 time_steps)"] --> B["후보 batch_size개<br/>#0 = 그대로<br/>나머지 = 후보마다 잡음 하나 (dv, dw)를<br/>묶음 전체에 더하고 제한으로 자름"]
  B --> C["후보마다 model_dt 걸음으로 굴려 봄"]
  C --> D["critic 비용의 합<br/>(253 이상인 칸에 닿으면 1,000,000)"]
  D --> E["가중치 = exp(−(비용−최소)/temperature)"]
  E --> F["가중 평균한 묶음 → smoothing_window 이동 평균"]
  F --> G["첫 명령을 낸다 · 묶음을 한 칸 당긴다"]
```

critic (저마다 `<id>.<Critic>.cost_weight`를 곱한다):

| Critic | 언제 | 벌점을 주는 것 |
|---|---|---|
| `CostCritic` | 늘 | 궤적이 지나는 칸들의 평균 비용 |
| `GoalCritic` | 목표까지 거리 < `GoalCritic.threshold_to_consider` | 궤적 점 ↔ 목표의 평균 거리 |
| `GoalAngleCritic` | 목표까지 거리 < `GoalAngleCritic.threshold_to_consider` | 궤적의 yaw ↔ 목표 yaw 차이 |
| `PathAlignCritic` | 목표까지 거리 ≥ GoalAngle의 문턱값 | 궤적 점(셋에 하나) ↔ 경로 거리 |
| `PathFollowCritic` | 목표까지 거리 ≥ `PathFollowCritic.threshold_to_consider` | 궤적의 끝 ↔ 경로에서 `offset_from_furthest`만큼 앞의 점 |
| `PathAngleCritic` | 목표까지 거리 ≥ GoalAngle의 문턱값이고, 앞 점 쪽 방향이 `max_angle_to_furthest`보다 많이 다를 때 | 궤적 점들이 앞 점을 바라보지 않는 정도 |
| `PreferForwardCritic` | 늘 | 뒤로 간 거리 |

| 파라미터 (`<id>.` 뒤) | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `batch_size` | int | `80` | > 0 |
| `time_steps` | int | `20` | > 0 |
| `model_dt` | double | `0.1` | > 0 |
| `vx_std` · `wz_std` | double | `0.2` · `0.2` | ≥ 0 |
| `vx_max` · `vx_min` | double | `0.22` · `-0.1` | >0 · ≤0 |
| `wz_max` | double | `1.5` | > 0 |
| `temperature` | double | `0.3` | > 0 |
| `smoothing_window` | int | `7` | ≥ 1 |
| `seed` | int | `0` | 난수 씨앗 (같은 결과를 다시 얻으려고) (읽기 전용) |
| `CostCritic.cost_weight` | double | `3.81` | ≥ 0 |
| `GoalCritic.cost_weight` · `.threshold_to_consider` | double | `5.0` · `1.0` | |
| `GoalAngleCritic.cost_weight` · `.threshold_to_consider` | double | `3.0` · `0.2` | |
| `PathAlignCritic.cost_weight` | double | `14.0` | |
| `PathFollowCritic.cost_weight` · `.threshold_to_consider` · `.offset_from_furthest` | double · double · int | `5.0` · `1.0` · `6` | |
| `PathAngleCritic.cost_weight` · `.offset_from_furthest` · `.max_angle_to_furthest` | double · int · double | `2.0` · `4` · `0.785` | |
| `PreferForwardCritic.cost_weight` | double | `5.0` | |
| `motion_model` | string | `"DiffDrive"` | `DiffDrive` 또는 `Omni` (`vy`도 뽑는다: 옆으로도 가는 로봇) |
| `vy_std` · `vy_max` | double | `0.2` · `0.5` | > 0 (`Omni`에서 쓴다) |

## Rotation Shim

```mermaid
stateDiagram-v2
  [*] --> Delegate
  Delegate --> Rotating: |방향 차이| > angular_dist_threshold
  Rotating --> Rotating: |방향 차이| > angular_disengage_threshold
  Rotating --> Delegate: |방향 차이| ≤ angular_disengage_threshold
  Delegate: primary_controller에 넘긴다
  Rotating: v = 0, 제자리에서 돈다
```

- **방향 차이**: 경로의 **첫 점**에서 `forward_sampling_distance` 이상 떨어진 첫 점(그런 점이 없으면 마지막 점)을 고르고, 로봇의 yaw와, 로봇에서 그 점을 보는 각도(기본) 또는 그 점의 yaw(`use_path_orientations=true`)의 차이를 본다.
- 들어가는 문턱값과 나오는 문턱값이 달라서(hysteresis) 경계에서 왔다 갔다 하지 않는다.
- 도는 속도는 `rotate_to_heading_angular_vel`을 목표로 하고, 각가속도 `max_angular_accel`과 "그 각도에서 아직 멈출 수 있는 속도"로 자른다. 지금 각속도는 `closed_loop=true`면 `odom` 값, 아니면 마지막에 내보낸 값이다.
- 돌기 전에 로봇이 있는 칸의 비용이 `max_cost_threshold` 이상이면 `NO_VALID_CONTROL`.
- 주 controller는 같은 등록부에서 `primary_controller.plugin`으로 만들고, 파라미터는 **`<id>.primary_controller.*`** 로 받는다.

| 파라미터 (`<id>.` 뒤) | 타입 | 기본값 | 검사 |
|---|---|---|---|
| `angular_dist_threshold` | double | `0.785` | 0 < x ≤ π |
| `angular_disengage_threshold` | double | `0.3925` | 0 < x ≤ π |
| `forward_sampling_distance` | double | `0.5` | > 0 |
| `rotate_to_heading_angular_vel` | double | `1.8` | > 0 |
| `max_angular_accel` | double | `3.2` | > 0 |
| `max_cost_threshold` | double | `254` | 0~255 |
| `simulate_ahead_time` | double | `1.0` | > 0 |
| `use_path_orientations` | bool | `false` | |
| `closed_loop` | bool | `true` | |
| `primary_controller.plugin` | string | `"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"` | 등록부에 있어야 함 (읽기 전용) |

## 예

```cpp
#include "srf_nav/nodes/controller_server_node.hpp"

// Rotation Shim in front, with DWB as the primary
std::map<std::string, srf_engine::ParamValue> params{
    {"controller_plugins", std::vector<std::string>{"FollowPath"}},
    {"FollowPath.plugin", std::string("nav2_rotation_shim_controller::RotationShimController")},
    {"FollowPath.angular_dist_threshold", 0.6},
    {"FollowPath.primary_controller.plugin", std::string("dwb_core::DWBLocalPlanner")},
    {"FollowPath.primary_controller.max_vel_x", 0.25}};
srf_nav::ControllerServerNode controller(context, *local, "controller_server", params);
```

서버 없이 플러그인만 시험하기 (테스트 `nav2_controller_plugins_choose_motion`과 같은 방법):

```cpp
#include "srf_nav/controllers/controller_plugins.hpp"

srf_engine::Node host(context, "plugin_host");
srf_nav::RegulatedPurePursuitController rpp;
rpp.configure(host, "FollowPath");
auto cmd = rpp.compute_velocity_commands(pose, srf_nav::Velocity{}, path, costmap, 0.05);
```

## 내 것 만들기

```cpp
#include "srf_nav/controllers/controller_plugins.hpp"

class MyController final : public srf_nav::NavControllerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override {
    NavControllerPlugin::configure(node, name);                 // fills node_, name_
    speed_ = node.declare_parameter<double>(name + ".speed", 0.2);
  }
  srf_nav::Velocity compute_velocity_commands(
      const srf_nav::Pose2& pose, const srf_nav::Velocity& velocity,
      const std::vector<srf_nav::Pose2>& path, const srf_nav::Costmap& costmap,
      double dt) override {
    local_plan_ = srf_nav::simulate(pose, speed_.value(), 0.0, 1.0, 0.1);  // for the viewer
    return {speed_.value(), 0.0};
  }
  std::string type() const override { return "my_pkg::MyController"; }
 private:
  srf_engine::Parameter<double> speed_;
};

auto registry = srf_nav::builtin_controllers();
registry.add("my_pkg::MyController", [] { return std::make_unique<MyController>(); });
// ControllerServerNode(context, local, name, params, registry)
```

`controller.hpp`에는 도우미 `closest_index`(경로를 다음 1 m만큼 살피고, 가까워지는 동안 되풀이한다), `advance_along_path`, `path_length`, `to_robot`, `blocked`, `in_collision`(footprint나 가운데 칸, 로봇 높이에서), `distance_to_path`, `simulate`, `wrap_angle`이 있다.

## ROS 2 Nav2와 견주면

- **같은 것**: 플러그인 이름, 주요 파라미터의 이름과 기본값(TurtleBot3 값 기준), `configure(parent, name)`에서 부모 노드를 받는 약속.
- **다른 것**:
  - 모두 **단순하게 다시 만든 것**이다. 예를 들면 RPP에는 비용에 따라 느려지기(`use_cost_regulated_linear_velocity_scaling`)가 없고, DWB의 critic은 고정된 여섯 개이며(플러그인 목록이 아니다), MPPI는 후보마다 잡음 하나를 묶음 전체에 더하고(시간 걸음마다가 아니다) 움직임 모델은 `DiffDrive`와 `Omni`다.
  - 충돌은 costmap에 `footprint`가 있으면 그 테두리(≥ 254)로, 없으면 **로봇의 가운데 점**(≥ 253, 로봇 둘레 처음 0.1 m는 무시)으로 본다. 높이 층이 있으면 로봇 높이에서 본다.
  - Rotation Shim이 도는 동안의 충돌 확인은 **로봇이 있는 칸 하나**만 본다(costmap에 footprint가 있으면 그 테두리).

## 주의할 점과 한계

- RPP와 DWB의 "끝점 가까이에서는 돌기만" 갈래는 controller_server의 `xy_goal_tolerance`(기본 0.25)가 먼저 걸린다. 그래서 플러그인의 값(`goal_dist_tol`, `xy_goal_tolerance`, 기본 0.2)이 서버의 값보다 작으면 사실상 쓰이지 않는다.
- Rotation Shim은 **경로의 첫 점을 기준으로** 방향 차이를 잰다. controller_server가 이미 지난 부분을 잘라 내므로 그 점은 로봇 바로 옆이다. 서버 없이 쓰면 경로를 직접 잘라야 한다.
- MPPI는 `dt` 인자를 무시하고 `model_dt`로 굴려 본다.

## 관련 문서

- [nav2 개요](README_KO.md) · [controller_server](controller_server_KO.md) · [costmap](costmap_KO.md)
- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)

## 소스 위치

- [`include/srf_nav/controllers/`](../../include/srf_nav/controllers/) — `controller.hpp` (바탕, 등록부, 도우미)와 플러그인마다의 헤더
- [`src/controllers/`](../../src/controllers/) — 구현, `controller_plugins.cpp` (기본 등록부)
- [`tests/test_nav2.cpp`](../../tests/test_nav2.cpp) — 플러그인만 따로 하는 테스트
