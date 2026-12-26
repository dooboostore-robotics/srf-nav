// 3D (드론처럼 높이가 있는 로봇) 길찾기: 높이 층 costmap · 3D 플래너 · 높이를 보는 컨트롤러 · 옆 / 위아래 속도.
//   기본값 (지상 로봇) 은 예전과 같다는 것도 같이 본다.
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_nav/planners/navfn_planner.hpp"
#include "srf_nav/planners/smac_planner_2d.hpp"
#include "srf_nav/planners/smac_planner_hybrid.hpp"
#include "srf_nav/planners/theta_star_planner.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

template <class Predicate>
bool eventually(Predicate predicate, double seconds = 3.0) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(seconds * 1000));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

srf_engine::msgs::OccupancyGrid free_map(int width, int height) {
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{0.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = static_cast<std::uint32_t>(width);
  map.info.height = static_cast<std::uint32_t>(height);
  map.data.assign(static_cast<std::size_t>(width) * height, 0);
  return map;
}

srf_engine::msgs::TransformStamped tf3(const std::string& parent, const std::string& child, double x, double y, double z) {
  srf_engine::msgs::TransformStamped message;
  message.header = srf_engine::msgs::Header{0.0, parent};
  message.child_frame_id = child;
  message.transform.translation = {x, y, z};
  message.transform.rotation = srf_engine::math::from_yaw(0.0);
  return message;
}

// 60 x 40 칸 (3 m x 2 m), 높이 15 층 (3 m). x = 1.4 ~ 1.5 m 에 높이 1 m 의 벽이 y 끝까지.
srf_nav::Costmap low_wall_costmap() {
  srf_nav::Costmap costmap(0.05, 60, 40, 0.0, 0.0);
  costmap.enable_voxels(15, 0.2, 0.0);
  for (int i = 28; i <= 29; ++i)
    for (int j = 0; j < 40; ++j)
      for (int k = 0; k <= 4; ++k) costmap.set_voxel_cost(i, j, k, srf_nav::LETHAL_OBSTACLE);
  costmap.inflate_voxels(0.1, 0.2, 3.0);
  return costmap;
}

}  // namespace

SRF_TEST(nav3d_costmap_voxels_answer_by_height_and_2d_stays_2d) {
  srf_nav::Costmap costmap(0.05, 40, 40, 0.0, 0.0);
  CHECK(!costmap.has_voxels());
  CHECK_EQ(costmap.cost_at(1.0, 1.0), costmap.cost_at(1.0, 1.0, 5.0));  // 높이 층이 없으면 z 는 보지 않는다
  costmap.enable_voxels(10, 0.2, 0.0);
  CHECK(costmap.has_voxels());
  costmap.set_voxel_cost(20, 20, 2, srf_nav::LETHAL_OBSTACLE);  // (1.025, 1.025, 0.5)
  costmap.inflate_voxels(0.1, 0.3, 3.0);
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, costmap.cost_at(1.025, 1.025, 0.5));
  CHECK_EQ(srf_nav::INSCRIBED_INFLATED_OBSTACLE, costmap.cost_at(1.025, 1.025, 0.7));  // 한 층 위: 몸 반경 안
  CHECK_EQ(srf_nav::INSCRIBED_INFLATED_OBSTACLE, costmap.cost_at(1.075, 1.025, 0.5));  // 같은 층 옆 칸
  CHECK(costmap.cost_at(1.275, 1.025, 0.5) > srf_nav::FREE_SPACE);                     // 팽창 꼬리
  CHECK_EQ(srf_nav::FREE_SPACE, costmap.cost_at(1.025, 1.025, 1.3));                  // 위로 멀면 비었다
  CHECK_EQ(srf_nav::FREE_SPACE, costmap.cost_at(1.025, 1.025));                        // 2D 층은 손대지 않았다
  CHECK_EQ(srf_nav::NO_INFORMATION, costmap.cost_at(1.0, 1.0, 2.5));                   // 층 밖
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, costmap.footprint_cost(1.0, 1.0, 0.0, -0.1));       // 몸이 층 밖이면 막힘
}

SRF_TEST(nav3d_voxel_layer_marks_the_height_band_and_forgets_removed_points) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  auto map = free_map(60, 40);
  map.data[5 * 60 + 5] = -1;  // 모르는 칸 하나
  sim.publish("map", map, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode global(context, "global_costmap",
                              {{"plugins", std::vector<std::string>{"static_layer", "voxel_layer", "inflation_layer"}},
                               {"robot_radius", 0.1},
                               {"inflation_radius", 0.2},
                               {"z_voxels", std::int64_t{15}},
                               {"z_resolution", 0.2}});
  std::vector<std::array<float, 3>> points;
  for (double y = 0.0; y < 2.0; y += 0.025)
    for (double z = 0.0; z <= 1.0; z += 0.05) points.push_back({1.5F, static_cast<float>(y), static_cast<float>(z)});
  for (double x = 0.0; x < 3.0; x += 0.1)  // 바닥 (z 0) 은 장애물이 아니다
    for (double y = 0.0; y < 2.0; y += 0.1) points.push_back({static_cast<float>(x), static_cast<float>(y), 0.0F});
  points.push_back({0.525F, 1.525F, 2.5F});  // max_obstacle_height (2 m) 위: 높이 층에만
  const std::vector<std::array<std::uint8_t, 3>> colors(points.size(), {128, 128, 128});
  const auto wall = srf_engine::make_cloud(points, colors, "map", 0.0);
  CHECK(eventually([&] {
    sim.publish("map_surface", wall, srf_engine::QOS_SENSOR_DATA);
    const auto c = global.costmap();
    return c && c->has_voxels() && c->cost_at(1.525, 1.0, 0.5) == srf_nav::LETHAL_OBSTACLE;
  }));
  const auto c = global.costmap();
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, c->cost_at(1.525, 1.0));           // 2D: 높이 구간을 찌부린 것
  CHECK_EQ(srf_nav::FREE_SPACE, c->cost_at(1.525, 1.0, 1.9));           // 벽 위 (1 m 위) 는 날 수 있다
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, c->cost_at(0.525, 1.525, 2.5));    // 머리 위 물체: 날 때는 막히고
  CHECK_EQ(srf_nav::FREE_SPACE, c->cost_at(0.525, 1.525));              // 바닥으로는 밑을 지나간다
  CHECK_EQ(srf_nav::FREE_SPACE, c->cost_at(0.525, 0.525));              // 바닥 점은 걸러졌다
  CHECK_EQ(srf_nav::FREE_SPACE, c->cost_at(0.525, 0.525, 0.5));
  CHECK_EQ(srf_nav::NO_INFORMATION, c->cost_at(0.275, 0.275, 1.1));     // 2D 의 모르는 칸은 모든 층에서 모른다
  // 같은 소스의 새 메시지에 벽이 없으면 costmap 에서도 사라진다 (지난 점이 남지 않는다)
  const auto empty = srf_engine::make_cloud({}, {}, "map", 0.0);
  CHECK(eventually([&] {
    sim.publish("map_surface", empty, srf_engine::QOS_SENSOR_DATA);
    const auto now = global.costmap();
    return now && now->cost_at(1.525, 1.0) == srf_nav::FREE_SPACE && now->cost_at(1.525, 1.0, 0.5) == srf_nav::FREE_SPACE;
  }));
}

SRF_TEST(nav3d_grid_planners_fly_over_a_low_wall) {
  const srf_nav::Costmap costmap = low_wall_costmap();
  srf_engine::Context context;
  srf_engine::Node node(context, "planner_host");
  srf_nav::NavfnPlanner navfn;
  navfn.configure(node, "Navfn");
  srf_nav::SmacPlanner2D smac;
  smac.configure(node, "Smac2D");
  srf_nav::ThetaStarPlanner theta;
  theta.configure(node, "Theta");
  const srf_nav::Pose2 start{0.5, 1.0, 0.0, 0.5};
  const srf_nav::Pose2 goal{2.5, 1.0, 0.0, 0.5};
  for (srf_nav::NavPlannerPlugin* planner : std::vector<srf_nav::NavPlannerPlugin*>{&navfn, &smac, &theta}) {
    const auto path = planner->create_plan_3d(costmap, start, goal);
    CHECK(path.size() > 10);
    double top = 0.0;
    bool clear = true;
    for (const auto& p : path) {
      top = std::max(top, p.z);
      clear = clear && costmap.cost_at(p.x, p.y, p.z) < srf_nav::INSCRIBED_INFLATED_OBSTACLE;
    }
    CHECK(top > 1.0);  // 벽 (1 m) 위로 넘어갔다
    CHECK(clear);
    CHECK_NEAR(2.5, path.back().x, 0.05);
    CHECK_NEAR(0.5, path.back().z, 0.11);
  }
  // 2D 지도로 막혔으면 같은 플래너가 3D 로 가는 것을 못 찾는다: 높이 층을 다 막은 벽은 넘을 수 없다
  srf_nav::Costmap tall = costmap;
  for (int j = 0; j < 40; ++j)
    for (int k = 0; k < 15; ++k) tall.set_voxel_cost(28, j, k, srf_nav::LETHAL_OBSTACLE);
  CHECK_THROWS_AS(navfn.create_plan_3d(tall, start, goal), srf_nav::PlannerError);
}

SRF_TEST(nav3d_line_clear_sees_every_cell_the_line_touches) {
  using srf_nav::Voxel;
  const auto clear = [](const Voxel& b, const Voxel& blocked) {
    const auto ok = [&](const Voxel& v) { return v != blocked; };
    const bool there = srf_nav::line_clear(Voxel{0, 0, 0}, b, ok);
    CHECK_EQ(there, srf_nav::line_clear(b, Voxel{0, 0, 0}, ok));
    return there;
  };
  for (const Voxel& touched : {Voxel{1, 0, 0}, Voxel{2, 0, 0}, Voxel{1, 1, 0}, Voxel{2, 1, 0}}) CHECK(!clear({3, 1, 0}, touched));  // 가운데에서 모서리를 지난다
  CHECK(!clear({2, 1, 0}, {1, 0, 0}) && !clear({2, 1, 0}, {1, 1, 0}) && clear({2, 1, 0}, {0, 1, 0}));
  CHECK(!clear({1, 1, 0}, {1, 0, 0}) && !clear({1, 1, 0}, {0, 1, 0}));                                // 모서리를 꼭 지난다: 양쪽 다
  CHECK(!clear({1, 1, 1}, {1, 1, 0}) && !clear({-1, -1, -1}, {0, -1, -1}) && clear({1, 1, 1}, {2, 1, 1}));  // 높이까지 셋이 함께
  CHECK(!clear({0, 0, 5}, {0, 0, 3}) && clear({0, 0, 5}, {0, 0, 6}));
}

SRF_TEST(nav3d_theta_star_2d_points_stay_out_of_blocked_cells) {
  srf_engine::Context context;
  srf_engine::Node node(context, "planner_host");
  srf_nav::ThetaStarPlanner theta;
  theta.configure(node, "Theta");
  srf_nav::Costmap costmap(0.05, 60, 40, 0.0, 0.0);
  for (int i = 25; i < 32; ++i)
    for (int j = 12; j < 26; ++j) costmap.set_cost(i, j, srf_nav::LETHAL_OBSTACLE);
  costmap.inflate(0.1, 0.2, 3.0);
  int blocked = 0;
  for (int from = 2; from < 38; from += 3)
    for (int to = 2; to < 38; to += 3)
      for (const auto& [x, y] : theta.create_plan(costmap, srf_nav::Pose2{0.3, 0.05 * from + 0.025}, srf_nav::Pose2{2.7, 0.05 * to + 0.025}))
        blocked += costmap.cost_at(x, y) >= srf_nav::INSCRIBED_INFLATED_OBSTACLE ? 1 : 0;
  CHECK_EQ(0, blocked);
}

SRF_TEST(nav3d_2d_plans_get_an_altitude_ramp_and_ground_paths_stay_flat) {
  srf_nav::Costmap flat(0.05, 60, 40, 0.0, 0.0);
  srf_engine::Context context;
  srf_engine::Node node(context, "planner_host");
  srf_nav::NavfnPlanner navfn;
  navfn.configure(node, "Navfn");
  srf_nav::SmacPlannerHybrid hybrid;  // SE2 탐색은 2D 그대로, 높이는 잇기만 한다
  hybrid.configure(node, "Hybrid");
  for (srf_nav::NavPlannerPlugin* planner : std::vector<srf_nav::NavPlannerPlugin*>{&navfn, &hybrid}) {
    const auto path = planner->create_plan_3d(flat, srf_nav::Pose2{0.3, 0.3, 0.0, 0.3}, srf_nav::Pose2{2.5, 1.5, 0.0, 2.0});
    CHECK(path.size() > 2);
    CHECK_NEAR(0.3, path.front().z, 1e-9);
    CHECK_NEAR(2.0, path.back().z, 1e-9);
    bool rising = true;
    for (std::size_t i = 1; i < path.size(); ++i) rising = rising && path[i].z >= path[i - 1].z;
    CHECK(rising);
    const auto ground = planner->create_plan_3d(flat, srf_nav::Pose2{0.3, 0.3, 0.0}, srf_nav::Pose2{2.5, 1.5, 0.0});
    const auto plain = planner->create_plan(flat, srf_nav::Pose2{0.3, 0.3, 0.0}, srf_nav::Pose2{2.5, 1.5, 0.0});
    CHECK_EQ(plain.size(), ground.size());
    bool same = plain.size() == ground.size();
    for (std::size_t i = 0; same && i < ground.size(); ++i)
      same = ground[i].x == plain[i].first && ground[i].y == plain[i].second && ground[i].z == 0.0;
    CHECK(same);  // 지상 로봇: 2D 경로 그대로, 높이 0
  }
}

SRF_TEST(nav3d_planner_server_carries_start_and_goal_altitude) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  sim.publish("map", free_map(60, 40), srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode global(context, "global_costmap", {{"robot_radius", 0.1}, {"inflation_radius", 0.2}});
  CHECK(eventually([&] { return global.costmap() != nullptr; }));
  srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"planner_plugins", std::vector<std::string>{"GridBased"}}});
  srf_nav::ComputePathToPoseGoal request;
  request.use_start = true;
  request.start.header = srf_engine::msgs::Header{0.0, "map"};
  request.start.pose.position = {0.3, 0.3, 0.3};
  request.goal.header = request.start.header;
  request.goal.pose.position = {2.5, 1.5, 1.5};
  const auto flying = planner.compute_path(request);
  CHECK_EQ(srf_nav::ComputePathToPoseResult::NONE, flying.error_code);
  CHECK(flying.path.poses.size() > 2);
  CHECK_NEAR(0.3, flying.path.poses.front().pose.position.z, 1e-9);
  CHECK_NEAR(1.5, flying.path.poses.back().pose.position.z, 1e-9);
  request.start.pose.position.z = 0.0;
  request.goal.pose.position.z = 0.0;
  const auto ground = planner.compute_path(request);
  bool flat = !ground.path.poses.empty();
  for (const auto& pose : ground.path.poses) flat = flat && pose.pose.position.z == 0.0;
  CHECK(flat);
}

// 바퀴 로봇 (plan_3d false): costmap 에 높이 층이 있어도 2D 로 찾는다. 2D 지도의 벽은 높이 층에 없어 3D 로 찾으면 뚫고 간다
SRF_TEST(nav3d_ground_planner_with_voxel_costmap_keeps_the_2d_map_walls) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  auto map = free_map(60, 40);
  for (int j = 0; j < 30; ++j) map.data[static_cast<std::size_t>(j) * 60 + 30] = 100;  // x = 1.5 m 벽, y 1.5 m 까지
  sim.publish("map", map, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer", "voxel_layer", "inflation_layer"}},
                                                         {"robot_radius", 0.1}, {"inflation_radius", 0.2}});
  CHECK(eventually([&] { return global.costmap() != nullptr && global.costmap()->has_voxels(); }));
  srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"planner_plugins", std::vector<std::string>{"GridBased"}}, {"plan_3d", false}});
  srf_nav::ComputePathToPoseGoal request;
  request.use_start = true;
  request.start.header = srf_engine::msgs::Header{0.0, "map"};
  request.start.pose.position = {0.5, 0.5, 0.0};
  request.goal.header = request.start.header;
  request.goal.pose.position = {2.5, 0.5, 0.0};
  const auto result = planner.compute_path(request);
  CHECK_EQ(srf_nav::ComputePathToPoseResult::NONE, result.error_code);
  bool around = !result.path.poses.empty(), went_above = false;
  for (const auto& pose : result.path.poses) {
    const auto& p = pose.pose.position;
    if (std::abs(p.x - 1.525) < 0.05 && p.y < 1.5) around = false;  // 벽 칸을 지나가면 안 된다
    went_above = went_above || p.y > 1.5;
  }
  CHECK(around);
  CHECK(went_above);
}

SRF_TEST(nav3d_planner_server_keep_altitude_flies_a_2d_goal_at_the_start_height) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  sim.publish("map", free_map(60, 40), srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode global(context, "global_costmap", {{"robot_radius", 0.1}, {"inflation_radius", 0.2}});
  CHECK(eventually([&] { return global.costmap() != nullptr; }));
  srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"keep_altitude", true}});
  srf_nav::ComputePathToPoseGoal request;
  request.use_start = true;
  request.start.header = srf_engine::msgs::Header{0.0, "map"};
  request.start.pose.position = {0.3, 0.3, 1.2};
  request.goal.header = request.start.header;
  request.goal.pose.position = {2.5, 1.5, 0.0};  // Viz 처럼 높이 없는 목표
  const auto result = planner.compute_path(request);
  CHECK_EQ(srf_nav::ComputePathToPoseResult::NONE, result.error_code);
  bool level = result.path.poses.size() > 2;
  for (const auto& pose : result.path.poses) level = level && pose.pose.position.z == 1.2;
  CHECK(level);
}

SRF_TEST(nav3d_dwb_and_mppi_strafe_only_when_asked) {
  srf_engine::Context context;
  srf_engine::Node node(context, "controller_host",
                        {{"Holo.min_vel_y", -0.3}, {"Holo.max_vel_y", 0.3}, {"Omni.motion_model", std::string("Omni")}});
  srf_nav::Costmap costmap(0.05, 60, 60, 0.0, 0.0);
  std::vector<srf_nav::Pose2> path;  // 로봇 (x 를 본다) 의 왼쪽 (+y) 으로 곧게
  for (int i = 0; i <= 20; ++i) path.push_back(srf_nav::Pose2{1.0, 1.0 + 0.05 * i, M_PI / 2.0});
  const srf_nav::Pose2 pose{1.0, 1.0, 0.0};
  srf_nav::DWBLocalPlanner plain;
  plain.configure(node, "Plain");
  CHECK_EQ(0.0, plain.compute_velocity_commands(pose, srf_nav::Velocity{}, path, costmap, 0.05).linear_y);
  srf_nav::DWBLocalPlanner holo;
  holo.configure(node, "Holo");
  CHECK(holo.compute_velocity_commands(pose, srf_nav::Velocity{}, path, costmap, 0.05).linear_y > 0.0);

  srf_nav::MPPIController diff;
  diff.configure(node, "Diff");
  srf_nav::MPPIController omni;
  omni.configure(node, "Omni");
  srf_nav::Velocity d, o;
  for (int i = 0; i < 15; ++i) {
    d = diff.compute_velocity_commands(pose, srf_nav::Velocity{0.0, 0.0, 0.2}, path, costmap, 0.05);  // odom 옆 속도는 DiffDrive 가 무시한다
    CHECK_EQ(0.0, d.linear_y);
    o = omni.compute_velocity_commands(pose, srf_nav::Velocity{}, path, costmap, 0.05);
  }
  CHECK(o.linear_y > 0.0);
  CHECK(o.linear_y <= 0.5 + 1e-9);
}

SRF_TEST(nav3d_controllers_check_collisions_at_their_own_altitude) {
  // x = 1.0 ~ 1.1 m 에 높이 1 m 의 벽 (높이 층에만 — 2D 층은 비었다)
  srf_nav::Costmap costmap(0.05, 100, 60, 0.0, 0.0);
  costmap.enable_voxels(15, 0.2, 0.0);
  for (int i = 20; i <= 21; ++i)
    for (int j = 0; j < 60; ++j)
      for (int k = 0; k <= 4; ++k) costmap.set_voxel_cost(i, j, k, srf_nav::LETHAL_OBSTACLE);
  costmap.inflate_voxels(0.1, 0.3, 3.0);
  std::vector<srf_nav::Pose2> path;
  for (int i = 0; i <= 40; ++i) path.push_back(srf_nav::Pose2{0.5 + 0.05 * i, 1.5, 0.0});
  srf_engine::Context context;
  srf_engine::Node node(context, "controller_host");
  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "FollowPath");
  CHECK_THROWS_AS(rpp.compute_velocity_commands(srf_nav::Pose2{0.8, 1.5, 0.0, 0.5}, srf_nav::Velocity{}, path, costmap, 0.05),
                  srf_nav::ControllerError);  // 벽 높이에서는 앞이 막혔다
  const auto above = rpp.compute_velocity_commands(srf_nav::Pose2{0.8, 1.5, 0.0, 2.0}, srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK(above.linear > 0.0);  // 벽 위에서는 지나간다
  CHECK_NEAR(2.0, rpp.local_plan().back().z, 1e-12);
  srf_nav::DWBLocalPlanner dwb;
  dwb.configure(node, "DWB");
  CHECK(dwb.compute_velocity_commands(srf_nav::Pose2{0.8, 1.5, 0.0, 2.0}, srf_nav::Velocity{}, path, costmap, 0.05).linear > 0.0);
}

SRF_TEST(nav3d_controller_server_climbs_first_then_follows_and_checks_goal_altitude) {
  srf_engine::Context context;
  srf_nav::CostmapNode local(context, "local_costmap",
                             {{"global_frame", "odom"},
                              {"plugins", std::vector<std::string>{"inflation_layer"}},
                              {"rolling_window", true},
                              {"width", 3.0},
                              {"height", 3.0}});
  srf_nav::ControllerServerNode controller(context, local, "controller_server",
                                           {{"cmd_vel_topic", "cmd_vel_nav"}, {"max_vel_z", 0.5}, {"altitude_gain", 1.0}});
  srf_engine::Node sim(context, "sim");
  srf_tf::TransformBroadcaster tf(sim);
  tf.send_transform(tf3("odom", "base_footprint", 0.0, 0.0, 0.3));
  std::atomic<double> vx{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<double> vz{std::numeric_limits<double>::quiet_NaN()};
  sim.subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_nav",
      [&](const srf_engine::msgs::Twist& twist) {
        vx.store(twist.linear.x);
        vz.store(twist.linear.z);
      },
      srf_engine::QOS_COMMAND);
  CHECK(eventually([&] { return local.costmap() != nullptr; }));
  srf_nav::FollowPathGoal goal;
  goal.path.header = srf_engine::msgs::Header{0.0, "odom"};
  for (int i = 0; i <= 40; ++i) {
    srf_engine::msgs::PoseStamped pose;
    pose.header = goal.path.header;
    pose.pose.position = {0.05 * i, 0.0, 1.0};
    pose.pose.orientation = srf_engine::math::from_yaw(0.0);
    goal.path.poses.push_back(pose);
  }
  srf_nav::FollowPathResult result;
  result.error_code = -1;
  std::thread follower([&] { result = controller.follow_path(goal); });
  // 0.3 m 에서 경로 높이 1.0 m: 앞으로 가지 않고 먼저 오른다
  CHECK(eventually([&] { return vz.load() > 0.4 && vx.load() == 0.0; }));
  tf.send_transform(tf3("odom", "base_footprint", 0.0, 0.0, 1.0));
  CHECK(eventually([&] { return vx.load() > 0.0 && std::abs(vz.load()) < 1e-9; }));  // 높이가 맞으면 2D 컨트롤러로 앞으로
  tf.send_transform(tf3("odom", "base_footprint", 2.0, 0.0, 1.6));
  CHECK(eventually([&] { return vz.load() < -0.4 && vx.load() == 0.0; }));  // xy 는 도착, 높이가 남았다 → 내려온다
  tf.send_transform(tf3("odom", "base_footprint", 2.0, 0.0, 1.0));
  follower.join();
  CHECK_EQ(srf_nav::FollowPathResult::NONE, result.error_code);
}

// 위치에 닿은 뒤 추정이 흔들려 허용 거리를 벗어나도 끝 방향만 맞춘다 (목표로 다시 향하면 좌우로 흔들린다)
SRF_TEST(nav3d_controller_server_keeps_the_goal_position_while_turning_to_the_goal_yaw) {
  srf_engine::Context context;
  srf_nav::CostmapNode local(context, "local_costmap",
                             {{"global_frame", "odom"},
                              {"plugins", std::vector<std::string>{"inflation_layer"}},
                              {"rolling_window", true},
                              {"width", 3.0},
                              {"height", 3.0}});
  srf_nav::ControllerServerNode controller(context, local, "controller_server", {{"cmd_vel_topic", "cmd_vel_nav"}});
  srf_engine::Node sim(context, "sim");
  srf_tf::TransformBroadcaster tf(sim);
  const auto place = [&](double x, double y, double yaw) {
    auto message = tf3("odom", "base_footprint", x, y, 0.0);
    message.transform.rotation = srf_engine::math::from_yaw(yaw);
    tf.send_transform(message);
  };
  place(2.0, 0.0, 1.0);  // 위치는 도착, 방향이 남았다
  std::atomic<double> v{std::numeric_limits<double>::quiet_NaN()}, w{0.0};
  sim.subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_nav",
      [&](const srf_engine::msgs::Twist& twist) {
        v.store(twist.linear.x);
        w.store(twist.angular.z);
      },
      srf_engine::QOS_COMMAND);
  CHECK(eventually([&] { return local.costmap() != nullptr; }));
  srf_nav::FollowPathGoal goal;
  goal.path.header = srf_engine::msgs::Header{0.0, "odom"};
  for (int i = 0; i <= 40; ++i) {
    srf_engine::msgs::PoseStamped pose;
    pose.header = goal.path.header;
    pose.pose.position = {0.05 * i, 0.0, 0.0};
    pose.pose.orientation = srf_engine::math::from_yaw(0.0);
    goal.path.poses.push_back(pose);
  }
  srf_nav::FollowPathResult result;
  result.error_code = -1;
  std::thread follower([&] { result = controller.follow_path(goal); });
  CHECK(eventually([&] { return w.load() < -0.1; }));
  place(2.0, -0.35, 1.0);  // 0.35 m 밖: 목표로 향하면 왼쪽 (+) 으로 돈다
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  CHECK(w.load() < -0.1);
  CHECK(std::abs(v.load()) < 1e-9);
  place(2.0, -0.35, 0.0);
  follower.join();
  CHECK_EQ(srf_nav::FollowPathResult::NONE, result.error_code);
}

SRF_TEST(nav3d_velocity_smoother_passes_lateral_and_vertical_speed) {
  srf_engine::Context context;
  srf_nav::VelocitySmootherNode smoother(context, "velocity_smoother", {{"max_linear_speed_z", 0.15}});
  srf_engine::Node sim(context, "sim");
  std::atomic<double> x{0.0}, y{0.0}, z{0.0};
  sim.subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_smoothed",
      [&](const srf_engine::msgs::Twist& t) {
        x.store(t.linear.x);
        y.store(t.linear.y);
        z.store(t.linear.z);
      },
      srf_engine::QOS_COMMAND);
  srf_engine::msgs::Twist command;
  command.linear.x = 0.1;
  command.linear.y = 0.2;
  command.linear.z = -0.3;  // 위아래 최대 0.15 로 잘린다
  CHECK(eventually([&] {
    sim.publish("cmd_vel_mux", command, srf_engine::QOS_COMMAND);
    return std::abs(x.load() - 0.1) < 1e-9 && std::abs(y.load() - 0.2) < 1e-9 && std::abs(z.load() + 0.15) < 1e-9;
  }));
}

SRF_TEST(nav3d_collision_monitor_checks_the_direction_of_a_strafe_and_passes_climb) {
  srf_engine::Context context;
  srf_nav::CollisionMonitorNode monitor(context, "collision_monitor",
                                        {{"polygons", std::vector<std::string>{"Front"}},
                                         {"Front.type", std::string("polygon")},
                                         {"Front.points", std::vector<double>{0.7, 0.2, 0.7, -0.2, 0.0, -0.2, 0.0, 0.2}},
                                         {"Front.action_type", std::string("stop")},
                                         {"Front.min_points", std::int64_t{1}}});
  srf_engine::Node sim(context, "sim");
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  static_tf.send_transform(tf3("base_footprint", "laser", 0.0, 0.0, 0.0));
  std::atomic<double> x{std::numeric_limits<double>::quiet_NaN()}, y{0.0}, z{0.0};
  sim.subscribe<srf_engine::msgs::Twist>(
      "cmd_vel",
      [&](const srf_engine::msgs::Twist& t) {
        y.store(t.linear.y);
        z.store(t.linear.z);
        x.store(t.linear.x);
      },
      srf_engine::QOS_COMMAND);
  srf_engine::msgs::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.angle_increment = 0.1;
  scan.range_max = 5.0;
  scan.ranges = {0.5F};  // 0.5 m 앞에 점 하나 — 앞 다각형 안
  const auto drive = [&](double vx, double vy, double vz) {
    x.store(std::numeric_limits<double>::quiet_NaN());
    scan.header.stamp = sim.now();
    sim.publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    srf_engine::msgs::Twist command;
    command.linear.x = vx;
    command.linear.y = vy;
    command.linear.z = vz;
    sim.publish("cmd_vel_mux", command, srf_engine::QOS_COMMAND);
  };
  // 옆 (+y) 으로 가면 앞의 점은 가는 길이 아니다 → 그대로, 위아래도 그대로
  CHECK(eventually([&] {
    drive(0.0, 0.2, 0.1);
    return eventually([&] { return std::abs(y.load() - 0.2) < 1e-9 && std::abs(z.load() - 0.1) < 1e-9; }, 0.3);
  }));
  CHECK_NEAR(0.0, x.load(), 1e-12);
  // 앞으로 비스듬히 (x 가 큰) 가면 점이 가는 길에 있다 → 멈춘다 (x · y 같이)
  drive(0.2, 0.05, 0.0);
  CHECK(eventually([&] { return x.load() == 0.0 && y.load() == 0.0; }));
}
