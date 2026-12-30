[English](costmap.md) · 한국어

# costmap — CostmapNode, 층, 필터

> **요약**: 지도(`map`), 레이저(`scan`), point cloud(`voxel_layer`), 지도 마커 구역(`map_markers`)을 차례로 겹쳐 **칸마다 0~255 비용**이 있는 격자를 만들고 `<name>/costmap`에 낸다. planner_server와 controller_server는 이 노드의 `costmap()`을 바로 읽는다.

## 언제 쓰나

- nav2를 쓰면 **늘 둘을 만든다**.
  - `global_costmap` — `map` 프레임, 지도 전체 크기, 경로 계획용.
  - `local_costmap` — `odom` 프레임, 로봇을 따라다니는 작은 창(rolling window), 레이저가 본 장애물, 경로 따라가기용.
- 지도 위의 **금지 구역**(keepout)이나 **천천히 가는 구역**(speed)이 주행에 영향을 주게 하고 싶을 때.

## 비용의 값

| 값 | 이름 | 뜻 | `OccupancyGrid`로 낼 때 |
|---|---|---|---|
| 0 | `FREE_SPACE` | 비었음 | 0 |
| 1~252 | (부풀린 비용) | 벽에서 멀수록 작다 | `1 + 97·(c−1)/251` |
| 253 | `INSCRIBED_INFLATED_OBSTACLE` | 로봇 가운데가 여기 있으면 몸이 벽에 닿는다 | 99 |
| 254 | `LETHAL_OBSTACLE` | 벽이나 장애물 | 100 |
| 255 | `NO_INFORMATION` | 모름 | −1 |

planner와 controller는 **253 이상을 막힌 것으로** 본다.

## 그림

`rebuild()` 한 번이 다음 차례로 층을 칠한다(`plugins`에 적힌 것만).

```mermaid
flowchart TD
  subgraph BASE["1. 바탕"]
    direction LR
    G1["global (rolling_window=false)<br/>static_layer: 지도를 그대로 복사<br/>지도의 크기 · 해상도 · 원점"]
    G2["local (rolling_window=true)<br/>로봇을 가운데 둔 width×height 창<br/>static_layer가 있고 지도의 프레임이 같으면 창 자리의 지도를 복사"]
  end
  BASE --> OB["2. obstacle_layer<br/>레이저로 기억한 장애물 칸 = 254"]
  OB --> VX["3. voxel_layer<br/>높이 범위 안의 cloud 점 = 254<br/>(2D 격자 + 선택: 높이 층)"]
  VX --> DN["4. denoise_layer<br/>작은 254 칸 묶음 = 0"]
  DN --> KO["5. keepout_filter<br/>kind 'keepout' 구역 안의 칸 = 254"]
  KO --> IN["6. inflation_layer<br/>254 칸 둘레로 비용을 퍼뜨림"]
  IN --> PUB["costmap_을 바꿔 끼움 → 'node_name/costmap'을 낸다 (latched)"]
  SP["speed_filter (따로, 주기적으로)<br/>로봇이 kind 'speed' 구역 안이면<br/>speed_limit을 낸다"]
```

다시 칠하는 때:

```mermaid
flowchart LR
  M["map을 받음"] --> R["rebuild()"]
  K["map_markers를 받음<br/>(keepout_filter가 있을 때)"] --> R
  T["타이머 1/update_frequency<br/>(rolling_window, obstacle_layer, voxel_layer가 있을 때)"] --> R
  S["scan을 받음"] --> O["장애물 칸 모음만 고침<br/>(다음 rebuild에서 칠한다)"]
```

## 동작

### static_layer

`map`(OccupancyGrid)을 칸마다 바꾼다: **65 이상 → 254**, 0~64 → 0, −1(모름) → `track_unknown_space`면 255, 아니면 0. 중간 비용은 만들지 않는다. 빈 지도(크기 0)가 오면 global costmap을 비우고 빈 격자를 낸다.

### obstacle_layer

- `observation_sources`의 source마다 `<source>.topic`을 구독한다.
- scan이 오면 센서 자리(scan 시각의 TF → 실패하면 가장 새 TF)에서 빔마다:
  - 빔이 지나간 칸을 **지운다** (`raytrace_max_range`까지, 아무것도 맞지 않은 빔이면 `range_max`까지).
  - 맞은 점이 `obstacle_max_range` 안이면 그 칸을 **장애물로 기억한다**.
- 기억은 `global_frame`의 (0, 0)을 기준으로 한 격자 좌표 모음이라 창이 움직여도 남는다. 시간이 지나도 흐려지지 않고, **빔이 지나갈 때만** 지워진다.
- `scan_period > 0`이면 그보다 자주 오는 scan은 버린다.
- rolling costmap에서는 창 밖으로 나간 기억을 잊는다.

### voxel_layer

point cloud 장애물이다. 높이가 있는 로봇(드론)이나 3D 센서용이다. `plugins`에 `voxel_layer`를 더한다.

- `point_cloud_sources`(기본 `map_surface`. 라이다의 `points` 토픽도 된다)의 source마다 `<source>.topic`(`PointCloud2`, `QOS_SENSOR_DATA`)을 구독한다.
- 다른 프레임의 cloud는 그 stamp의 TF로 `global_frame`으로 옮긴다(실패하면 가장 새 TF, 그것도 없으면 버린다).
- **메시지 하나가 그 source의 지금 장애물 전부다**: 앞의 점들은 버린다. 빔으로 지우기도, 시간이 지나 사라지기도 없다.
- `min_obstacle_height ≤ z ≤ max_obstacle_height`(z는 `global_frame` 기준)인 점은 2D 격자에서 254가 된다. `z_voxels > 0`이면 점을 (`max_obstacle_height`보다 높아도) 그 높이 층에도 표시한다: 층 `k`는 `[origin_z + k·z_resolution, origin_z + (k+1)·z_resolution)`을 덮는다.
- 2D 지도(`static_layer`)에는 높이가 없으므로 **모르는** 칸만 높이 층으로 복사한다. 지도의 벽은 거기 없다. 벽은 cloud에서 와야 한다. `keepout_filter`는 모든 층에 적용된다.
- `z_voxels = 0`이면 순수한 2D costmap 그대로다(cloud를 바닥으로 내려 찍기만 한다).
- `cloud_min_range`(기본 0.0 m)는 센서에서 그보다 가까운 점을 버린다 — 손목 카메라 앞에 있는 로봇 자신의 그리퍼처럼 카메라의 최소 거리 안에 든 것. 아직 센서 프레임인 cloud에만 적용한다.
- 부풀리기는 층마다 한다. 벽의 위나 아래로 내접 반지름 안에 있는 칸은 253이 된다.
- 높이 층이 있으면 controller와 behavior는 로봇 높이에서 충돌을 보고(층 밖의 높이는 막힌 것으로 친다), Navfn, Theta\*, Smac 2D는 3D로 계획할 수 있다 ([planners.md](planners_KO.md#3d-계획)).
- `<node_name>/costmap_voxels`(`PointCloud2`, latched)도 낸다: 비용이 있는 복셀마다 색 있는 점 하나. 장애물은 바깥쪽 복셀만 보내고, 점마다 16번째 바이트가 종류다(1–253 비용, 254 장애물, 255 위가 트인 장애물). 점이 120 000개를 넘으면 부풀린 비용의 약한 끝부터 버리고, 그래도 많으면 점을 솎는다.

### footprint clearing

`obstacle_layer.footprint_clearing_enabled` · `voxel_layer.footprint_clearing_enabled`(기본 `true`, Nav2와 같다): 로봇 footprint 아래의 칸(테두리와 안쪽. `footprint`가 없으면 `robot_radius` 원)은 그 센서 층의 장애물이 아니다 — 로봇 자신의 팔을 보는 카메라가 로봇을 막지 않는다. 로봇 아래의 지도 벽(`static_layer`)과 금지 구역은 남는다. 그런 칸은 장애물 기억에서도 뺀다. 2D 격자만 지우고 높이 층은 지우지 않는다. footprint 밖으로 뻗은 팔은 여전히 장애물로 표시된다.

### denoise_layer

Nav2의 `DenoiseLayer`다: 이어진 254 칸 묶음이 `denoise_layer.minimal_group_size`칸**보다 작으면**(기본 2: 외딴 칸) 0이 된다. `denoise_layer.group_connectivity_type`이 8(기본)이면 모서리만 닿은 칸도 잇고, 4면 옆면이 닿은 칸만 잇는다. 센서 층들 뒤, keepout과 부풀리기 앞에서 2D 격자에만 돈다(높이 층은 아니다). `static_layer`가 같은 costmap에 있으면 지도의 작은 묶음도 지워진다. 값을 올리기 전에 실제 장애물이 몇 칸인지 견준다: 일부만 보이는 작은 물체는 5 cm 칸으로 2에서 4칸일 수 있다.

### keepout_filter

`map_markers`에서 `kind == "keepout"`인 구역마다, 바닥에 내려 찍은 다각형(다각형은 그대로, 상자는 네 모서리로, 공은 원으로 어림)을 costmap 프레임으로 옮겨(TF) **가운데가 다각형 안에 있는 칸을 254로** 칠한다. 부풀리기 **앞에** 칠하므로 구역 둘레에도 부풀린 비용이 생긴다.

### inflation_layer

**가장자리** 254 칸(위, 아래, 왼쪽, 오른쪽에 254가 아닌 칸이 있는 것)에서만 동그란 도장을 찍는다(내접 반지름 = `robot_radius`, 또는 footprint의 가장 가까운 변). 거리 `d`에 대해:

- `d ≤ robot_radius` → 253 (내접 반지름 = 몸이 닿는다)
- `robot_radius < d ≤ inflation_radius` → `252 · exp(−cost_scaling_factor · (d − robot_radius))`

이미 있는 더 큰 값은 그대로 둔다. 모르는 칸(255)은 253 이상인 값만 덮어쓴다.

```mermaid
flowchart LR
  W["벽 (254)"] --- A["d ≤ robot_radius<br/>253"] --- B["지수로 줄어듦<br/>252·e^(−k(d−r))"] --- C["d > inflation_radius<br/>원래 값"]
```

### speed_filter

`update_frequency`마다 로봇 자세(`global_frame → robot_base_frame`)를 보고, 로봇이 들어 있는 `kind == "speed"` 구역들의 `properties.speed_limit`(m/s) 가운데 **가장 작은 것**을 `speed_limit` 토픽(latched)에 낸다. 모든 구역 밖이면 0(= 제한 없음)을 낸다. **값이 바뀔 때만** 낸다. controller_server가 이 값을 따른다.

### footprint

`footprint`는 `robot_base_frame` 기준의 다각형을 적은 글 `"[[x, y], ...]"`이다. 비었거나 `"[]"`(기본)이면 `robot_radius` 원이다. footprint가 있으면 부풀리기는 그 내접 반지름(가장 가까운 변)을 쓰고, controller, Rotation Shim, behavior는 자세마다 다각형 테두리가 254에 닿는지 보며, planner는 여전히 가운데 칸만 본다.

## 인터페이스

### 토픽

| 방향 | 이름 (파라미터) | 타입 | QoS | 언제 |
|---|---|---|---|---|
| 입력 | `map` (`map_topic`) | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | `static_layer` |
| 입력 | `<source>.topic` (기본 `scan`) | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` | `obstacle_layer` |
| 입력 | `<source>.topic` (기본 `map_surface`) | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | `voxel_layer` |
| 입력 | `map_markers` (`markers_topic`) | `srf_msgs/MapMarkers` | `QOS_LATCHED` | `keepout_filter`나 `speed_filter` |
| 입력 | `tf`, `tf_static` | | | 늘 |
| 출력 | `<node_name>/costmap` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | rebuild마다 |
| 출력 | `<node_name>/costmap_voxels` | `sensor_msgs/PointCloud2` | `QOS_LATCHED` | 높이 층이 있을 때 rebuild마다 |
| 출력 | `speed_limit` (`speed_limit_topic`) | `nav2_msgs/SpeedLimit` | `QOS_LATCHED` | `speed_filter`, 값이 바뀔 때 |

파라미터 `enable_costmap`(과 `enable_costmap_voxels`): `false`면 빈 격자(cloud)를 한 번 내고 그만 낸다(costmap은 계속 계산하고 쓴다). `true`면 다시 낸다. `enable_speed_limit=false`는 내기만 멈춘다: 마지막 속도 제한은 그대로 남는다.

### 서비스

| 이름 | 타입 | 하는 일 |
|---|---|---|
| `<노드 이름>/clear_entirely_<노드 이름>` | `std_srvs/Trigger` | 센서가 찍은 장애물을 모두 잊고 다시 칠한다. 지도와 구역은 그대로다. 실제로 있는 것은 다음 스캔이 다시 찍는다. 로봇의 자리를 새로 정한 (`initialpose`) 뒤에 부른다: 틀린 자리에 찍은 것은 라이다가 닿지 않아 그대로 남는다 |

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `global_frame` | string | `"map"` | | costmap의 프레임 (local은 `odom`) |
| `robot_base_frame` | string | `"base_footprint"` | | |
| `plugins` | string[] | `["static_layer", "inflation_layer"]` | `static_layer` · `obstacle_layer` · `voxel_layer` · `denoise_layer` · `inflation_layer` · `keepout_filter` · `speed_filter`만 | 켤 층과 필터 (칠하는 차례는 위 그림대로 고정) (읽기 전용) |
| `robot_radius` | double | `0.1` | > 0 | 로봇 반지름 = 내접 반지름 (m) |
| `footprint` | string | `"[]"` | `[]` 또는 다각형 | [footprint](#footprint) 참고 |
| `inflation_radius` | double | `0.55` | > 0 | 부풀리기가 끝나는 거리 (m) |
| `cost_scaling_factor` | double | `3.0` | > 0 | 부풀린 비용이 줄어드는 빠르기 |
| `track_unknown_space` | bool | `true` | | 지도의 −1을 255(모름)로 할지 0(빔)으로 할지 |
| `map_topic` | string | `"map"` | | 읽기 전용 |
| `rolling_window` | bool | `false` | | 로봇을 따라다니는 창 (읽기 전용) |
| `width` · `height` | double | `3.0` · `3.0` | > 0 | 창 크기 (m, rolling일 때) |
| `resolution` | double | `0.05` | > 0 | 칸 크기 (m, rolling일 때. global은 지도의 해상도를 쓴다) |
| `update_frequency` | double | `5.0` | > 0 | rebuild와 speed_filter의 주기 (Hz. `set_parameters`로 바꾸면 타이머를 다시 만든다) |
| `scan_period` | double | `0.0` | ≥ 0 | scan 사이의 최소 간격 (s). 0 = 모두 쓴다 |
| `observation_sources` | string[] | `["scan"]` | | obstacle_layer의 source 이름들 (읽기 전용) |
| `<source>.topic` | string | source 이름 | | (obstacle_layer가 있을 때만 선언) (읽기 전용) |
| `obstacle_max_range` | double | `2.5` | > 0 | 이보다 먼 점은 장애물로 넣지 않는다 (m) |
| `raytrace_max_range` | double | `3.0` | > 0 | 지우는 빔의 최대 길이 (m) |
| `markers_topic` | string | `"map_markers"` | | 읽기 전용 |
| `speed_limit_topic` | string | `"speed_limit"` | | |

`voxel_layer`가 있을 때만 선언된다 (높이 값은 바꾸면 바로 다시 칠한다):

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `point_cloud_sources` | string[] | `["map_surface"]` | | source 이름들 (읽기 전용) |
| `<source>.topic` | string | source 이름 | | 읽기 전용 |
| `min_obstacle_height` | double | `0.05` | | 더 낮은 점은 무시한다 (바닥), m |
| `max_obstacle_height` | double | `2.0` | | 더 높은 점은 2D 격자에 넣지 않는다, m. 높이 층(`z_voxels`)에는 넣는다 |
| `z_voxels` | int | `16` | 0–1024 | 높이 층의 수, 0 = 2D만 |
| `z_resolution` | double | `0.2` | > 0 | 층의 두께, m |
| `origin_z` | double | `0.0` | | 0번 층의 바닥, m |
| `cloud_min_range` | double | `0.0` | ≥ 0 | 센서에서 이보다 가까운 점은 버린다 (m). 센서 프레임의 cloud용 |

그 층이 `plugins`에 있을 때만 선언된다 (바꾸면 바로 다시 칠한다):

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `obstacle_layer.footprint_clearing_enabled` · `voxel_layer.footprint_clearing_enabled` | bool | `true` | | [footprint clearing](#footprint-clearing) 참고 |
| `denoise_layer.minimal_group_size` | int | `2` | 1–1000000 | 이보다 작은 묶음을 지운다. 1이면 아무것도 지우지 않는다 |
| `denoise_layer.group_connectivity_type` | int | `8` | 4 또는 8 | 한 묶음으로 잇는 이웃 |

### C++ 접근 함수

| 함수 | 돌려주는 것 |
|---|---|
| `costmap()` | `std::shared_ptr<const Costmap>` — 마지막으로 다 만든 격자 (없으면 `nullptr`). 통째로 바꿔 끼우므로 갖고 있는 포인터는 안전하게 읽을 수 있다 |
| `get_robot_pose()` | `std::optional<Pose2D>` — `global_frame`에서 본 로봇의 x, y, yaw |
| `get_robot_z()` | `std::optional<double>` — `global_frame`에서 본 로봇의 높이 |
| `get_robot_footprint()` | `std::vector<Point>` — `footprint` 다각형, 없으면 빈 것 |
| `get_inscribed_radius()` · `get_circumscribed_radius()` | `footprint`의 가장 가까운 변 · 가장 먼 모서리까지의 거리 (m). 없으면 둘 다 `robot_radius` |
| `global_frame()` · `robot_base_frame()` · `buffer()` | 프레임 이름과 TF buffer |

## 예

```cpp
#include "srf_nav/nodes/costmap_node.hpp"

// Global: map + keepout zones + inflation + speed zones
auto global = std::make_unique<srf_nav::CostmapNode>(
    context, "global_costmap",
    std::map<std::string, srf_engine::ParamValue>{
        {"global_frame", std::string("map")},
        {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
        {"robot_radius", 0.22},
        {"inflation_radius", 0.55},
        {"cost_scaling_factor", 3.0}});

// Local: laser obstacles + keepout zones + inflation, 3×3 m around the robot
auto local = std::make_unique<srf_nav::CostmapNode>(
    context, "local_costmap",
    std::map<std::string, srf_engine::ParamValue>{
        {"global_frame", std::string("odom")},
        {"plugins", std::vector<std::string>{"obstacle_layer", "keepout_filter", "inflation_layer"}},
        {"rolling_window", true}, {"width", 3.0}, {"height", 3.0}, {"resolution", 0.05},
        {"update_frequency", 10.0},
        {"observation_sources", std::vector<std::string>{"scan"}},
        {"scan.topic", std::string("scan")},
        {"robot_radius", 0.22}, {"inflation_radius", 0.35}});
```

구역은 `map_marker` 노드가 내는 `map_markers`로 들어온다. 예를 들면 kind `keepout` 다각형 하나와, `properties: speed_limit=0.15`인 kind `speed` 다각형 하나 ([노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md)).

## ROS 2 Nav2와 견주면

- **같은 것**: 비용의 값(0/253/254/255)과 `OccupancyGrid`로 바꾸는 규칙, 부풀리기 식, 층 이름, `<name>/costmap` 토픽, `SpeedLimit`의 약속.
- **다른 것**:
  - 층은 플러그인이 아니라 **이름으로 켜는 고정된 일곱 가지**이고, 칠하는 차례도 고정이다.
  - **costmap filter는 mask 이미지가 아니라 지도 마커 구역으로 만든다** (`keepout_filter`, `speed_filter`). `filter_info` 서버나 mask 토픽이 없다.
  - planner는 `footprint` 다각형을 무시한다 (가운데 칸만).
  - 장애물 기억은 시간이 지나도 사라지지 않는다. `voxel_layer`는 cloud 하나를 장애물 전부로 본다: 빔 추적도 복셀 지우기도 없다.
  - static_layer에는 중간 비용(`unknown_cost_value`, `lethal_cost_threshold` 파라미터)이 없다. 문턱값 65는 코드의 상수다.
  - lifecycle이 없다. `clear_entirely_<이름>`은 `nav2_msgs/ClearEntireCostmap`이 아니라 `Trigger`로 답하고, `clear_around_*` · `clear_except_*` 서비스는 없다.

## 주의할 점과 한계

- rolling이 아닌 costmap에서 `obstacle_layer`를 쓰려면 바탕을 줄 **지도(static_layer)** 가 필요하다.
- 장애물 기억은 지우지 않으면 계속 쌓인다. 빔이 닿지 않는 곳(예: 레이저 뒤)의 장애물은 남는다.
- 모양이나 부풀리기 값(`robot_radius`, `footprint`, `inflation_radius`, `cost_scaling_factor`, `track_unknown_space`, `resolution`, `width`, `height`)을 `set_parameters`로 바꾸면 static만 있는 costmap이라도 바로 다시 만든다. `resolution`을 바꾸면 기억한 장애물을 버린다(다음 scan이 다시 표시한다).
- rolling costmap에 static_layer가 있어도 **지도의 프레임이 costmap의 프레임과 같을 때만** 지도를 복사한다 (`map` 지도를 `odom` costmap에 넣지 않는다).
- keepout 구역이 다른 프레임에 있고 그 TF가 아직 없으면 그 구역은 건너뛴다(TF가 생긴 뒤의 rebuild에서 칠한다 — global costmap은 지도나 마커가 바뀔 때만 다시 만들므로 늦을 수 있다).
- global과 local 양쪽에 `speed_filter`를 켜면 둘 다 같은 `speed_limit` 토픽에 낸다. 한쪽에만 켠다.

## 관련 문서

- [nav2 개요](README_KO.md) · [planner_server](planner_server_KO.md) · [controller_server](controller_server_KO.md)
- [map_marker](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_marker_KO.md) (구역 만들기) · [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md)

## 소스 위치

- [`include/srf_nav/nodes/costmap_node.hpp`](../../include/srf_nav/nodes/costmap_node.hpp) · [`costmap_node.cpp`](../../src/nodes/costmap_node.cpp)
- [`include/srf_nav/costmap/costmap.hpp`](../../include/srf_nav/costmap/costmap.hpp) · [`costmap.cpp`](../../src/costmap/costmap.cpp) — 격자, 부풀리기, 변환 표
- [`tests/test_costmap_filters.cpp`](../../tests/test_costmap_filters.cpp) — keepout과 speed filter 테스트 · [`tests/test_nav_3d.cpp`](../../tests/test_nav_3d.cpp) — voxel layer와 3D 주행
