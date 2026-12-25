[English](README.md) · 한국어

# srf-nav

**어디로 갈지만 알려 주면, 길은 로봇이 찾는다.** ROS 2에서 쓰던 이름 그대로인 Nav2 스타일 내비게이션을 순수 C++로 만들었다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-nav).

![웹 뷰어에 뜬 방 지도: 로봇, 목적지까지 계획한 길, 금지 구역과 천천히 갈 구역](docs/images/front/hero.jpg)

*계획한 길(주황)이 로봇에서 목적지까지 간다. 천천히 갈 구역을 지나고 금지 구역은 비켜 간다. 시뮬레이션.*

| 목적지로 간다 | 가면 안 되는 곳을 안다 | 달리거나 난다 |
|---|---|---|
| `navigate_to_pose`를 보내면 길을 찾아 따라가고, 달라지면 다시 찾는다. 막히면 돌거나 물러나거나 기다렸다가 다시 간다. | 벽과 라이다에 보이는 것 둘레에 여유를 둔다. 지도에 금지 구역과 천천히 갈 구역을 그리면 로봇이 지킨다. | 같은 planner와 controller가 높이까지 다뤄 드론에도 쓴다(시뮬레이션에서 해 봤다). 바퀴 로봇은 달라지는 것이 없다. |

## 해 보기: 벽을 돌아가는 길

가로세로 3 m, 벽 하나, 질문 하나: 건너편으로 어떻게 가나? 답은 길 위의 점(단위 m)이다. 벽 위쪽 틈까지 올라갔다가 다시 내려온다:

```text
0.53 0.53
0.68 1.33
0.88 2.12
1.68 2.58
2.12 1.83
2.12 1.03
```

```cpp
#include <cstdio>
#include <thread>
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

int main() {
  srf_engine::Context context;
  srf_engine::msgs::OccupancyGrid map;  // 3 x 3 m in cells of 0.05 m
  map.info.width = map.info.height = 60;
  map.data.assign(60 * 60, 0);
  for (int y = 0; y < 40; ++y) map.data[y * 60 + 30] = 100;  // wall, open above 2 m

  srf_engine::Node(context, "map_source").publish("map", map, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode costmap(context, "global_costmap", {{"robot_radius", 0.1}});
  srf_nav::PlannerServerNode planner(context, costmap);
  while (!costmap.costmap()) std::this_thread::sleep_for(std::chrono::milliseconds(10));

  srf_nav::ComputePathToPoseGoal goal;
  goal.use_start = true;
  goal.start.pose.position = {0.5, 0.5, 0.0};
  goal.goal.pose.position = {2.5, 0.5, 0.0};
  const auto path = planner.compute_path(goal).path.poses;
  for (std::size_t i = 0; i < path.size(); i += 16)
    std::printf("%.2f %.2f\n", path[i].pose.position.x, path[i].pose.position.y);
}
```

로봇도 설정 파일도 필요 없다. [내 프로젝트에서 쓰기](#7-내-프로젝트에서-쓰기)의 `CMakeLists.txt`로 빌드한다. 로봇을 달리게 하려면 controller와 navigator를 더한다: [전체 예](docs/nav2/README_KO.md#예-전체-묶음).

## 무엇이 들어 있나

ROS 2 스타일 C++ 로보틱스 프레임워크인 [srf](https://github.com/dooboostore-robotics/srf)용 내비게이션이다. **Nav2 스타일 스택**(costmap, global planner, local controller, recovery behavior, behavior tree navigator), 그 주변에서 동작하는 독립 **주행 노드**(가벼운 A\* navigator, velocity smoother, collision monitor), **frontier 탐색**, wire codec이 딸린 nav2 **메시지**, 그리고 srf-viz용 **뷰어 패널**이 들어 있다.

지도 노드는 [srf-map](https://github.com/dooboostore-robotics/srf-map)에 있다. 액션 이름, 메시지, 플러그인 이름은 ROS 2 Nav2와 같다. 모든 것이 `srf_nav/` 아래 `srf_nav` 네임스페이스에 있다 — 경로가 곧 라이브러리이고 곧 네임스페이스다. 클래스, 메시지, 액션, 서비스 이름은 일부러 Nav2의 것을 그대로 쓴다.

## 노드

| 노드 (클래스) | 기본 이름 | 하는 일 | 문서 |
|---|---|---|---|
| `srf_nav::BtNavigatorNode` | `bt_navigator` | `navigate_to_pose` / `navigate_through_poses`를 받아 plan → follow → recover → replan을 실행 | [bt_navigator.md](docs/nav2/bt_navigator_KO.md) |
| `srf_nav::PlannerServerNode` | `planner_server` | `compute_path_to_pose` / `compute_path_through_poses`: global costmap 위의 경로(Navfn, Theta\*, Smac 2D, Smac Hybrid) | [planner_server.md](docs/nav2/planner_server_KO.md) · [planners.md](docs/nav2/planners_KO.md) |
| `srf_nav::ControllerServerNode` | `controller_server` | `follow_path`: local costmap을 보고 매 주기 속도를 계산(Regulated Pure Pursuit, DWB, MPPI, Rotation Shim) | [controller_server.md](docs/nav2/controller_server_KO.md) · [controllers.md](docs/nav2/controllers_KO.md) |
| `srf_nav::BehaviorServerNode` | `behavior_server` | `spin` · `backup` · `wait` recovery behavior | [behavior_server.md](docs/nav2/behavior_server_KO.md) |
| `srf_nav::CostmapNode` | (지정) | 지도, 라이다, map-marker 구역(keepout, speed)을 겹쳐 셀마다 cost를 매김; global과 local 인스턴스 | [costmap.md](docs/nav2/costmap_KO.md) |
| `srf_nav::NavigatorNode` | `navigator` | 노드 하나로 하는 가벼운 내비게이션: `map` 위에서 `goal_pose` / `goal_poses`까지 A\*, 그다음 경로 추종 | [navigator.md](docs/navigator_KO.md) |
| `srf_nav::VelocitySmootherNode` | `velocity_smoother` | 속도 명령을 최대 속도와 가속도로 제한; 입력이 끊기면 0까지 서서히 줄임 | [velocity_smoother.md](docs/velocity_smoother_KO.md) |
| `srf_nav::CollisionMonitorNode` | `collision_monitor` | 마지막 안전 단계: 라이다 점이 로봇 주변 구역(속도에 따라 모양을 바꿀 수 있음)에 들어오면 명령을 멈추거나, 늦추거나, 제한 | [collision_monitor.md](docs/collision_monitor_KO.md) |
| `srf_nav::FrontierExplorerNode` | `explore` | `explore` 액션: 지도가 완성될 때까지 frontier로 `navigate_to_pose` goal을 보냄 | [frontier_explorer.md](docs/frontier_explorer_KO.md) |

planner와 controller는 이름으로 등록되는 플러그인(`NavPlannerPlugin`, `NavControllerPlugin`)이며, 직접 만들어 추가할 수 있다([planners.md › Writing your own](docs/nav2/planners_KO.md#내-것-만들기), [controllers.md](docs/nav2/controllers_KO.md)).

## 흐름

```mermaid
flowchart LR
  G["앱 · 뷰어"] -- "navigate_to_pose" --> BT["bt_navigator"]
  BT --> PS["planner_server<br/>global costmap"]
  BT --> CS["controller_server<br/>local costmap"]
  BT -- "막히면" --> BS["behavior_server<br/>돌기 · 후진<br/>기다리기"]
  CS & BS -- "cmd_vel_nav" --> V["twist_mux<br/>velocity_smoother"]
  V --> C["collision_monitor<br/>라이다"]
  C -- "cmd_vel" --> W["바퀴"]
```

짜임 · 스레드 · 실패와 취소: [architecture](docs/architecture_KO.md). 메시지의 모든 칸과 오류 코드: [messages](docs/messages_KO.md).

## 액션, 서비스, 토픽

모든 이름은 전역이다(노드 이름 접두사 없음; `Context`당 nav2 스택 하나).

| 이름 | 종류 | 노드 | 메시지 |
|---|---|---|---|
| `navigate_to_pose` · `navigate_through_poses` | 액션 | bt_navigator | `nav2_msgs/NavigateToPose` · `NavigateThroughPoses` |
| `compute_path_to_pose` · `compute_path_through_poses` | 액션 | planner_server | `nav2_msgs/ComputePathToPose` · `ComputePathThroughPoses` |
| `follow_path` | 액션 | controller_server | `nav2_msgs/FollowPath` |
| `spin` · `backup` · `wait` | 액션 | behavior_server | `nav2_msgs/Spin` · `BackUp` · `Wait` |
| `is_path_valid` | 서비스 (한 프로세스 안) | planner_server | `nav2_msgs/IsPathValid` |
| `planner_server/list_plugins` · `controller_server/list_plugins` | 서비스 | 그 이름의 노드 | `std_msgs/String` → `std_msgs/String` 에 JSON |
| `plan` | 토픽 (latched) | planner_server, bt_navigator, navigator | `nav_msgs/Path` |
| `local_plan` | 토픽 | controller_server | `nav_msgs/Path` |
| `<costmap_name>/costmap` | 토픽 (latched) | CostmapNode, navigator (`global_costmap/costmap`, `local_costmap/costmap`) | `nav_msgs/OccupancyGrid` |
| `<costmap_name>/costmap_voxels` | 토픽 (latched) | CostmapNode (`voxel_layer`) | `sensor_msgs/PointCloud2` |
| `<node>/set_parameters` 의 `enable_<topic>` | 파라미터 | 모든 노드 | bool: 그 토픽을 낸다 (`enable_cmd_vel`, `enable_costmap`, `enable_plan`, …) |
| `speed_limit` | 토픽 (latched) | CostmapNode (`speed_filter`) → controller_server | `nav2_msgs/SpeedLimit` |
| `goal_status` | 토픽 (latched) | bt_navigator, navigator | `std_msgs/String` |
| `goal_pose` · `goal_poses` → `cmd_vel_nav` | 토픽 | navigator | `geometry_msgs/PoseStamped` · `nav_msgs/Path` → `geometry_msgs/Twist` |
| `cmd_vel_mux` → `cmd_vel_smoothed` | 토픽 | velocity_smoother | `geometry_msgs/Twist` |
| `cmd_vel_mux` + `scan` → `cmd_vel`, `collision_status` | 토픽 | collision_monitor | `geometry_msgs/Twist`, `sensor_msgs/LaserScan` → `geometry_msgs/Twist`, `std_msgs/String` |
| `explore` | 액션 | frontier_explorer | `std_msgs/String` goal / result |

### 3D 주행 (고도가 있는 로봇)

발자국 비우기 말고는 모두 선택 기능이며, 그 기본값에서는 지상 로봇의 동작이 그대로다.

- **Costmap**: `plugins`에 `voxel_layer`를 넣으면 `PointCloud2`(`point_cloud_sources`, 기본 `map_surface`)의 `min_obstacle_height`~`max_obstacle_height`(0.05~2.0 m) 점이 장애물이 되고, `z_voxels`·`z_resolution`·`origin_z`(16 · 0.2 · 0.0) 높이 층에도 표시된다. 한 메시지가 그 소스의 장애물 전체다(광선 지우기 없음). `cloud_min_range`(0.0 m)보다 센서에 가까운 점은 버린다(손목 카메라에 찍힌 자기 그리퍼) — 센서 좌표로 온 구름에 쓴다. 2D 지도의 벽은 높이 층에 들어가지 않는다.
- **Costmap 잡음**: `obstacle_layer` · `voxel_layer`에서 로봇 발자국 안의 칸을 비운다(`<층>.footprint_clearing_enabled`, 기본 `true`). `plugins`에 `denoise_layer`를 넣으면 `denoise_layer.minimal_group_size`(2)칸보다 작은 장애물 무리를 지운다. 둘 다 Nav2와 같다.
- **Planner**: 높이 층이 있으면 Navfn · Theta\* · Smac 2D가 3D로 탐색하고, 그 밖에는 2D 경로에 시작→목표 높이를 잇는다. `plan_3d`(기본 `true`; 바퀴 로봇은 `false`), `keep_altitude`(기본 `false`; 목표 z=0을 "지금 높이 유지"로 봄).
- **Controller**: `max_vel_z`>0이면 `linear.z`로 경로 높이를 따라간다(`altitude_gain` 1.0, `altitude_lookahead_dist` 0.5, `general_goal_checker.z_goal_tolerance` 0.15). 높이 차가 허용치를 넘으면 먼저 오르내린다. 옆 이동 `linear.y`: DWB `max_vel_y`, MPPI `motion_model: Omni`.
- **velocity_smoother · collision_monitor**: `linear.y` / `linear.z`도 통과시킨다(`max_linear_speed_y|z`, `max_linear_accel_y|z`).
- **한계**: recovery는 지상 동작만 한다. `navigate_through_poses`와 `compute_path_through_poses`는 2D 경유점(z=0)에서 높이를 유지하지 못한다.

파라미터 전체는 [docs/nav2](docs/nav2/README_KO.md)를 본다.

### 프로세스 간 통신: wire codec

`srf_nav::register_codecs()`(`srf_nav/codecs.hpp`)는 navigate / compute-path 액션 네 개와, `srf_map::register_codecs()`를 통해 지도 서비스(불러오기 · 저장 · 삭제 · 지도 파일)의 codec을 srf-engine의 peer network에 등록한다(`net::register_action_codec`, `net::register_rpc_codec`). 바이트는 `tests/test_nav_codecs.cpp`가 고정해 둔다. 서로 통신하는 앱은 같은 srf 버전으로 빌드해야 한다(연결할 때 peer 프로토콜 버전을 확인한다). `follow_path`, `spin`, `backup`, `wait`, `is_path_valid`는 codec이 없어 한 `Context` 안에서만 쓴다. 여러 번 호출해도 안전하며, `BtNavigatorNode`, `PlannerServerNode`, `FrontierExplorerNode`, 뷰어 플러그인은 스스로 호출한다. 이 goal이나 호출을 다른 프로세스로 보내기만 하는 프로세스에서는 직접 호출한다.

일반적인 속도 명령 흐름: nav2 / navigator → `cmd_vel_nav` → `twist_mux`([srf-mux](https://github.com/dooboostore-robotics/srf-mux)) → `velocity_smoother` → `collision_monitor` → `cmd_vel` → 바퀴 controller. 전체 데이터 흐름은 [docs/nav2/README.md](docs/nav2/README_KO.md)를 본다.

## 시작하기

블록을 순서대로 복사한다. 2026-12-15 에 macOS와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 보았다 (srf-tf 와 srf-map 이 필요해지기 전이다).

### 1. 사전 준비

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd · libsodium(srf-engine용) — 그 외에는 없다.

CMake는 [srf-tf](https://github.com/dooboostore-robotics/srf-tf)와 [srf-map](https://github.com/dooboostore-robotics/srf-map)도 같은 방식(옆 폴더, 없으면 GitHub에서 받기; `SRF_TF_DIR`, `SRF_MAP_DIR`)으로 가져온다.

**macOS** — Xcode Command Line Tools(컴파일러, git, zlib)와 CMake용 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev
```

macOS에서는 Apple Clang 21(Xcode 27) + CMake 3.28, GCC 13 + CMake 3.28(Ubuntu 24.04), GCC 15 + CMake 4.2(Ubuntu 26.04)로 테스트했다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/srf-nav.git && cd srf-nav
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 라이브러리에는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine)이 필요하다. 이 저장소 옆에 체크아웃이 있으면(`../srf-engine` 또는 `-DSRF_ENGINE_DIR=/path`) 그것을 쓰고, 없으면 첫 configure 때 GitHub에서 내려받으므로(`-DSRF_ENGINE_GIT_TAG=main`) 네트워크가 필요하다. 빌드를 빠르게 하려면 `-G Ninja`를 붙인다(`brew install ninja` / `sudo apt install ninja-build`).

`SRF_NAV_BUILD_TESTS`(기본값: 이 저장소가 최상위 프로젝트이면 on, 아니면 상위 프로젝트의 `SRF_BUILD_TESTS`)로 테스트를 켜고 끈다.

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1`이 보여야 한다(`srf_nav_tests`: 목표 지점까지 주행하는 Nav2 스타일 스택 전체, 모든 planner와 controller 플러그인, costmap filter, wire codec, frontier 탐색, 파라미터, 3D 주행). 동시성 스트레스 테스트는 `SRF_STRESS=1`일 때만 실행된다.

### 6. 실행해 보기

```bash
./build/srf_nav2_bench
```

벽이 있는 10 × 10 m 지도를 만들고 그 위에서 global planner와 local controller마다 시간을 재어 한 줄씩 출력한다. 예: `Navfn (A*)  32.157 ms/op`. 2026-12-24 에 다른 일로 바쁜 노트북(Intel(R) Core(TM) Ultra 9 275HX, load average 18–33)에서 5번 잰 값, 중앙값(가장 작은 값–큰 값): Navfn 32.2 ms (20.3–41.7), MPPI 0.310 ms (0.166–0.330). 한 번 도는 데 15–21초 걸렸다. 이 스택으로 주행하는 완전한 로봇은 [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator/blob/main/README_KO.md#시작하기)와 [srf-examples](https://github.com/dooboostore-robotics/srf-examples/blob/main/README_KO.md#시작하기)에 있다.

### 7. 내 프로젝트에서 쓰기

CMake의 FetchContent를 쓰면 직접 clone할 것이 없다(프로젝트에 이미 그 target이 없으면 srf-engine, srf-tf, srf-map도 함께 받아진다):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_nav GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-nav.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_nav)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

또는 `libs/` 아래에 git submodule로 두는 방법도 있다([srf-examples](https://github.com/dooboostore-robotics/srf-examples)가 이렇게 한다). 엔진을 먼저, srf-nav를 마지막에 추가한다:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-tf.git libs/srf-tf
git submodule add https://github.com/dooboostore-robotics/srf-map.git libs/srf-map
git submodule add https://github.com/dooboostore-robotics/srf-nav.git libs/srf-nav
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-tf)
add_subdirectory(libs/srf-map)
add_subdirectory(libs/srf-nav)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

`GIT_TAG main`은 최신 커밋을 따라간다. 빌드를 재현 가능하게 하려면 커밋 해시로 고정한다. 예제 코드는 다음 절에 있다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake가 너무 오래되었다(Ubuntu 22.04에는 3.22가 들어 있다). [Kitware의 APT 저장소](https://apt.kitware.com/)나 `pip install cmake`로 새 버전을 설치한다.
- **첫 configure가 `srf_engine`에서 멈추거나 실패함** — GitHub에서 srf-engine을 clone하는 중이다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone한 뒤(`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure한다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure하거나 `build/`를 지운다.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile generator에서 숫자 없는 `-j`는 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4`를 쓴다. 코어와 RAM이 더 많다면(작업당 약 1 GB) 숫자를 올리거나, 알아서 적당한 숫자를 고르는 `-G Ninja`로 configure한다.

## srf 프로젝트에서 쓰기

[시작하기 › 7](#7-내-프로젝트에서-쓰기)처럼 라이브러리를 빌드에 추가한 다음 노드를 만든다:

```cpp
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}}});
srf_nav::CostmapNode local(context, "local_costmap", {{"global_frame", "odom"}, {"rolling_window", true},
                                                    {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}}});
srf_nav::PlannerServerNode planner(context, global);       // costmap은 빌려 쓰는 것: 먼저 만들고, 더 오래 살아 있게 한다
srf_nav::ControllerServerNode controller(context, local);
srf_nav::BtNavigatorNode navigator(context);               // 이제 navigate_to_pose goal을 보내면 된다
```

완전한 예제(파라미터, behavior, goal 보내기)는 [docs/nav2/README.md › Example](docs/nav2/README_KO.md#예-전체-묶음)에 있다.

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어용 패널이며, `viz/` 아래에 있다:

| 뷰어 | 라이브러리 (`viz/`) | 뷰어의 main에서 등록 | 플러그인 id |
|---|---|---|---|
| Qt | `srf_nav::viz_qt` (`viz/qt/srf_nav_qt_plugins.hpp`) | `srf_nav::viz::register_qt_plugins(registry, options.plugins);` | `slam` (dock "SLAM / Map"), `navigation` (dock "Navigation"), `mapeditor` (tab "Map Editor") |
| 터미널 | `srf_nav::viz_tui` (`viz/tui/slam_plugin.hpp` · `navigation_plugin.hpp`; 모델은 `viz/core` = `srf_nav::viz_core`) | `registry.add("slam", [] { return std::make_unique<srf_nav::viz::SlamTuiPlugin>(); });` (`NavigationTuiPlugin`도) | `slam` (SLAM 켜기/끄기 · 저장 · 구멍 채우기 · 불러오기 · 내리기 · 삭제 · 상태), `navigation` (지도에서 고르는 초기 위치 · 목표 · 웨이포인트 · 미리보기 · 출발 · 취소 · 진행) |
| Web | `srf_nav::viz_web` (`viz/web/srf_nav_web_plugins.hpp`) | `srf_nav::viz::register_web_plugins(registry, {"slam", "navigation", "mapeditor"});` | `slam`, `navigation`, `mapeditor` |

웹 뷰어에서 `navigation` 은 global / local costmap · plan · local plan · 보낸 목표 · 웨이포인트도 2D · 3D 화면에 그리고, 지도 클릭 (목표 · Initialpose Estimate · 웨이포인트: `host.addMapTool`) 을 맡는다. 3D 탭에는 높이 층 costmap(`costmap_voxels`)이 부피로 그려지고, 목표를 놓아 높이·방향을 정한 뒤 보낼 수 있다(Qt 뷰어도 같다). `nav/navigate_to_pose` · `nav/compute_path_to_pose`는 선택 값 `z`를 받는다. 플러그인이 읽는 토픽 (costmap, `plan`, `local_plan`, `goal_status`, `slam_status`, `map`, `map_list`, `map_name`, `map_status`, `collision_status`) 은 플러그인이 중계한다.

SLAM / Map 패널(웹 · Qt · 터미널)은 보고 있는 앱에서 실제로 도는 SLAM 구성을 보인다(`viz/core/slam_config.hpp`): `odom` · `slam_status` · `map_surface`를 내는 노드와 그 플러그인, 켜진 bool 파라미터, 받는 값 · 내는 값과 Hz. 뷰어에 이름을 적어 두지 않는다. 받는 값 하나를 두고 할 말은 노드나 앱이 이름이 `<노드>: <토픽>`인 diagnostic으로 한다. 지도를 저장할 때 구멍을 어떻게 채울지(cartographer `fill_holes_3d` · `fill_holes_2d`)도 여기서 고른다. SLAM을 나중에 시작하는 앱은 서비스 `planned_nodes`(`Empty` → `String`, `srf/apps/<id>`의 `endpoints` · `services` JSON)를 내고 그 노드들의 파라미터 서비스를 대신 답하면, 패널이 "시작 전"으로 보인다.

웹 플러그인은 `srf_viz::web::VizWebPlugin`이다. `configure()`는 이 저장소의 `viz/web/www`(`plugins/slam.js`, `slam_config.js`, `navigation.js`, `mapeditor.js`)를 gateway의 정적 폴더에 추가하고, 패널이 호출하는 gateway RPC를 붙인다 — `nav/navigate_to_pose`, `nav/compute_path_to_pose`, `nav/navigate_through_poses`, `nav/compute_path_through_poses`, `nav/cancel`, `nav/list_plugins`(navigation)과 `map/load`, `map/save`, `map/delete`, `map/unload`, `map/slam_mode`, `map/image`, `map/image_put`, `map/copy`(slam, mapeditor), `slam/config`(slam). 이름과 파라미터는 srf-viz 코어가 예전에 제공하던 것과 같으므로, `navigation`을 등록하면 코어 뷰어의 클릭해서 이동하기와 취소(`www/app.js`)가 계속 동작한다.

**SLAM / Map** 패널은 고른 로봇의 지도 목록만 보여 주고 (`이름 · origin/id`, 불러온 지도의 id 도), **다른 로봇에서 지도 복사해 오기** 버튼이 있다. 팝업에서 다른 로봇과 그 로봇의 지도, 저장할 이름 (기본은 원래 이름, 있으면 `-2`…) 을 고르고 **복사하고 사용** (복사 → `map/load` → localization) 이나 **복사만** 을 누른다. 복사는 gateway RPC `map/copy` {from: 로봇 꼬리표, name, as} 가 (`map.yaml`, `map.pgm`, 있으면 `map.id`, `markers.yaml`, `surface.ply`, `splats.ply`, `slam_state.bin` 까지) `get_map_file` / `put_map_file` ([srf-map](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md#지도-id-mapid)) 로 한다. 로봇마다 `map_list` 에 지도와 그 origin · id 가 같이 온다 (`[{name, origin, id}]`).

![SLAM / Map 패널: 다른 로봇의 지도 복사](docs/images/slam-map-copy.png)

각 라이브러리는 해당 srf-viz target과 `srf_nav::srf_nav`가 있는 곳에서만 빌드된다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되므로, 앱 뷰어가 직접 `viz/`를 추가한다 — 여러 번 추가해도 안전하다:

```cmake
add_subdirectory(<path>/srf-nav/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
target_link_libraries(my_viz_web PRIVATE srf_nav::viz_web)   # 또는 srf_nav::viz_qt
```

이 저장소의 `CMakeLists.txt`도 `add_subdirectory(viz)`로 끝난다. 예: srf-examples의 `recycling-ws/viz/web`, `default-ws/viz/web`, `default-ws/viz/qt`.

## 디렉터리 구성

```
include/srf_nav/   msgs.hpp · codecs.hpp
                   nodes/ (bt_navigator · planner_server · controller_server · behavior_server · costmap · navigator · velocity_smoother · collision_monitor · frontier_explorer)
                   costmap/ · planners/ · controllers/
src/               implementation, mirroring include/srf_nav/
tests/             srf_nav_tests: test_nav2 · test_nav2_concurrency · test_costmap_filters · test_nav_codecs
                   test_explore · test_nav_parameters · test_nav_3d · test_viz_map_image · test_viz_nav_text
benchmarks/        nav2_bench.cpp (srf_nav2_bench)
viz/               viewer plugins: core/ qt/ web/ (+ web/www/plugins/*.js) tui/ tests/ — see "Viewer plugins"
docs/              nav2/ (stack overview, one page per server, plugins) · navigator · velocity_smoother · collision_monitor
                   frontier_explorer · architecture · messages
```

## 문서

| 문서 | 내용 |
|---|---|
| [Architecture](docs/architecture_KO.md) · [Messages](docs/messages_KO.md) | 짜임, 스레드, 실패와 취소 · 모든 칸과 오류 코드, Nav2와 비교 |
| [nav2 개요](docs/nav2/README_KO.md) | 구성 요소 · 데이터 흐름 · goal 하나를 단계별로 · 액션과 토픽 이름 · 전체 예제 · 플러그인 고르기 · ROS 2 Nav2와 비교 |
| [bt_navigator](docs/nav2/bt_navigator_KO.md) · [planner_server](docs/nav2/planner_server_KO.md) · [controller_server](docs/nav2/controller_server_KO.md) · [behavior_server](docs/nav2/behavior_server_KO.md) · [costmap](docs/nav2/costmap_KO.md) | 노드마다 한 페이지: 인터페이스, 파라미터, 동작, 주의할 점 |
| [Global planner](docs/nav2/planners_KO.md) · [Local controller](docs/nav2/controllers_KO.md) | 내장 플러그인과 직접 만들기 |
| [navigator](docs/navigator_KO.md) · [velocity_smoother](docs/velocity_smoother_KO.md) · [collision_monitor](docs/collision_monitor_KO.md) | 독립 주행 노드 |
| [frontier_explorer](docs/frontier_explorer_KO.md) | 탐사 (지도 노드 `map_server` · `map_saver` · `map_catalog` 는 [srf-map](https://github.com/dooboostore-robotics/srf-map)으로 옮겼다) |

## 라이선스

MIT — [LICENSE](LICENSE)를 본다.
