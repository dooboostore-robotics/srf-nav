#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/controllers/rotation_shim_controller.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

using srf_engine::ParamValue;

constexpr int kMapWidth = 80;
constexpr int kMapHeight = 60;
constexpr double kMapResolution = 0.05;

srf_engine::msgs::OccupancyGrid make_map() {
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{0.0, "map"};
  map.info.resolution = kMapResolution;
  map.info.width = kMapWidth;
  map.info.height = kMapHeight;
  map.info.origin.position = {0.0, 0.0, 0.0};
  map.data.assign(static_cast<std::size_t>(kMapWidth) * kMapHeight, 0);
  // x = 1.0m에 벽. y = 0.9~1.5m는 통로.
  const int wall_x = static_cast<int>(1.0 / kMapResolution);
  for (int y = 0; y < kMapHeight; ++y) {
    if (y >= 18 && y < 30) {
      continue;
    }
    map.data[static_cast<std::size_t>(y) * kMapWidth + wall_x] = 100;
  }
  return map;
}

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                            std::chrono::duration<double>(seconds));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

srf_engine::msgs::TransformStamped transform(const std::string& parent, const std::string& child, double x,
                                        double y, double yaw) {
  srf_engine::msgs::TransformStamped message;
  message.header = srf_engine::msgs::Header{1.0, parent};
  message.child_frame_id = child;
  message.transform.translation = {x, y, 0.0};
  message.transform.rotation = srf_engine::math::from_yaw(yaw);
  return message;
}

}  // namespace

SRF_TEST(nav2_costmap_layers_and_planner_plugins) {
  srf_engine::Context context;
  srf_engine::Node map_source(context, "map_source");
  map_source.publish("map", make_map(), srf_engine::QOS_LATCHED);

  srf_nav::CostmapNode global(
      context, "global_costmap",
      {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}},
       {"robot_radius", 0.1},
       {"inflation_radius", 0.3},
       {"cost_scaling_factor", 3.0}});
  CHECK(wait_until([&] { return global.costmap() != nullptr; }));

  const auto costmap = global.costmap();
  CHECK(costmap != nullptr);
  CHECK_EQ(kMapWidth, costmap->width);
  CHECK_EQ(kMapHeight, costmap->height);
  CHECK_NEAR(kMapResolution, costmap->resolution, 1e-9);
  int lethal = 0;
  for (const std::uint8_t value : costmap->costs) {
    if (value == srf_nav::LETHAL_OBSTACLE) {
      ++lethal;
    }
  }
  CHECK(lethal > 0);
  CHECK_EQ(std::int8_t{100}, srf_nav::translate_cost(srf_nav::LETHAL_OBSTACLE));
  CHECK_EQ(std::int8_t{-1}, srf_nav::translate_cost(srf_nav::NO_INFORMATION));

  srf_nav::PlannerServerNode planner(
      context, global, "planner_server",
      {{"planner_plugins", std::vector<std::string>{"GridBased", "Theta", "Smac2D", "SmacHybrid"}},
       {"GridBased.plugin", "nav2_navfn_planner::NavfnPlanner"},
       {"Theta.plugin", "nav2_theta_star_planner::ThetaStarPlanner"},
       {"Smac2D.plugin", "nav2_smac_planner::SmacPlanner2D"},
       {"SmacHybrid.plugin", "nav2_smac_planner::SmacPlannerHybrid"},
       {"SmacHybrid.minimum_turning_radius", 0.2}});

  srf_nav::ComputePathToPoseGoal request;
  request.goal.header = srf_engine::msgs::Header{1.0, "map"};
  request.goal.pose.position = {2.5, 1.2, 0.0};
  request.use_start = true;
  request.start.header = srf_engine::msgs::Header{1.0, "map"};
  request.start.pose.position = {0.3, 1.2, 0.0};
  for (const auto& id : {"GridBased", "Theta", "Smac2D", "SmacHybrid"}) {
    request.planner_id = id;
    const auto result = planner.compute_path(request);
    if (result.error_code != srf_nav::ComputePathToPoseResult::NONE) {
      std::cerr << "planner " << id << " failed: " << result.error_code << " " << result.error_msg << "\n";
    }
    CHECK_EQ(srf_nav::ComputePathToPoseResult::NONE, result.error_code);
    CHECK(result.path.poses.size() > 2);
    CHECK_NEAR(2.5, result.path.poses.back().pose.position.x, 1e-6);
    CHECK_NEAR(1.2, result.path.poses.back().pose.position.y, 1e-6);
  }

  // 웨이포인트 미리보기(compute_path_through_poses)도 nav2 표준 액션 결과를 낸다.
  srf_nav::ComputePathThroughPosesGoal through;
  through.start = request.start;
  through.use_start = true;
  through.planner_id = "GridBased";
  through.goals.push_back(request.goal);
  srf_engine::msgs::PoseStamped second;
  second.header = request.goal.header;
  second.pose.position = {2.5, 2.0, 0.0};
  through.goals.push_back(second);
  const auto through_result = planner.compute_path_through_poses(through);
  CHECK_EQ(srf_nav::ComputePathThroughPosesResult::NONE, through_result.error_code);
  CHECK(through_result.path.poses.size() > 4);
  CHECK_NEAR(2.5, through_result.path.poses.back().pose.position.x, 1e-6);
  CHECK_NEAR(2.0, through_result.path.poses.back().pose.position.y, 1e-6);
}

SRF_TEST(nav2_controller_plugins_choose_motion) {
  srf_engine::Context context;
  srf_engine::Node node(context, "plugin_host");

  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);
  std::vector<srf_nav::Pose2> path;
  for (int index = 0; index <= 20; ++index) {
    path.push_back(srf_nav::Pose2{0.1 + 0.05 * index, 0.5, 0.0});
  }

  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "FollowPath");
  const auto rpp_command =
      rpp.compute_velocity_commands(srf_nav::Pose2{0.1, 0.5, 0.0},
                                    srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK(rpp_command.linear > 0.0);
  CHECK_NEAR(0.0, rpp_command.angular, 1e-6);
  CHECK(!rpp.local_plan().empty());

  srf_nav::DWBLocalPlanner dwb;
  dwb.configure(node, "DWB");
  const auto dwb_command =
      dwb.compute_velocity_commands(srf_nav::Pose2{0.1, 0.5, 0.0},
                                    srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK(dwb_command.linear >= 0.0);
  CHECK(!dwb.local_plan().empty());

  srf_nav::MPPIController mppi;
  mppi.configure(node, "MPPI");
  const auto mppi_command =
      mppi.compute_velocity_commands(srf_nav::Pose2{0.1, 0.5, 0.0},
                                     srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK(mppi_command.linear <= 0.22 + 1e-9);
  CHECK(std::abs(mppi_command.angular) <= 1.5 + 1e-9);
  CHECK(!mppi.local_plan().empty());
}

// 웨이포인트에서 되돌아오는 경로: 가장 가까운 점은 앞으로만 간다 (전체에서 찾으면 돌아오는 쪽을 잡아 제자리에서 흔들렸다)
SRF_TEST(nav2_controller_server_path_progress_does_not_jump_to_the_return_leg) {
  using srf_nav::Pose2;
  std::vector<Pose2> path;
  for (int i = 0; i <= 10; ++i) path.push_back(Pose2{0.1 * i, 0.0, 0.0});         // 0..10: 동쪽으로
  for (int i = 9; i >= 0; --i) path.push_back(Pose2{0.1 * i, 0.05, 3.14159});     // 11..20: 5 cm 옆으로 되돌아온다
  const Pose2 near_return{0.5, 0.04, 0.0};
  CHECK_EQ(srf_nav::closest_index(near_return, path), std::size_t{5});  // 컨트롤러도 앞 1 m 안에서만 (돌아오는 쪽 아님)
  CHECK_EQ(srf_nav::advance_along_path(near_return, path, 0, 1.0), std::size_t{5});
  CHECK_EQ(srf_nav::advance_along_path(Pose2{1.0, 0.0, 0.0}, path, 5, 1.0), std::size_t{10});
  const auto back = srf_nav::advance_along_path(Pose2{0.5, 0.05, 3.14159}, path, 10, 1.0);
  CHECK_EQ(back, std::size_t{15});
  CHECK_EQ(srf_nav::advance_along_path(Pose2{1.0, 0.0, 0.0}, path, back, 1.0), back);  // 뒤로는 안 간다
  CHECK_EQ(srf_nav::advance_along_path(Pose2{1.0, 0.0, 0.0}, path, 0, 0.3), std::size_t{10});  // 창보다 멀리 앞이면 따라잡는다
  // 끝점 (0, 0.05) 은 가는 길의 시작 옆 — 남은 길이로 아직 도착이 아님을 안다 (controller_server 가 쓴다)
  const std::vector<Pose2> remaining(path.begin() + 1, path.end());
  CHECK(srf_nav::path_length(remaining) > 1.5);
  CHECK(srf_nav::path_length(std::vector<Pose2>(path.end() - 2, path.end())) < 0.15);
}

// 끝점 옆을 지나 나갔다 돌아오는 경로 (웨이포인트가 끝점보다 멀다): 가는 길에 끝 방향만 맞추고 서 버리면 안 된다 (nav2 는 carrot 까지의 거리로 본다)
SRF_TEST(nav2_rpp_passes_the_goal_on_the_way_out) {
  srf_engine::Context context;
  srf_engine::Node node(context, "rpp_out_and_back_host");
  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);
  std::vector<srf_nav::Pose2> path;
  for (int index = 0; index <= 20; ++index) path.push_back(srf_nav::Pose2{1.0 + 0.05 * index, 2.5, 0.0});
  for (int index = 19; index >= 3; --index) path.push_back(srf_nav::Pose2{1.0 + 0.05 * index, 2.5, 0.0});  // 끝점 (1.15, 2.5)
  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "FollowPath");
  CHECK(rpp.compute_velocity_commands(srf_nav::Pose2{1.0, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05).linear > 0.05);
  // 정말 끝에 오면 선 채 끝 방향으로 돈다
  const std::vector<srf_nav::Pose2> end{srf_nav::Pose2{1.0, 2.5, 0.0}, srf_nav::Pose2{1.1, 2.5, 1.57}};
  const auto turn = rpp.compute_velocity_commands(srf_nav::Pose2{1.0, 2.5, 0.0}, srf_nav::Velocity{}, end, costmap, 0.05);
  CHECK_NEAR(0.0, turn.linear, 1e-9);
  CHECK(turn.angular > 0.0);
}

// 끝 방향 맞추기는 carrot 이 경로의 끝일 때만, use_rotate_to_heading 일 때만: 짧은 lookahead · 후진의 꺾임에서 가는 길에 서 버렸다
SRF_TEST(nav2_rpp_turns_to_the_goal_yaw_only_at_the_end_of_the_path) {
  srf_engine::Context context;
  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);
  srf_engine::Node near(context, "rpp_short_lookahead_host", {{"FollowPath.lookahead_dist", 0.15}});  // goal_dist_tol (0.2) 보다 짧다
  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(near, "FollowPath");
  std::vector<srf_nav::Pose2> straight;
  for (int index = 0; index <= 40; ++index) straight.push_back(srf_nav::Pose2{1.0 + 0.05 * index, 2.5, 0.0});
  CHECK(rpp.compute_velocity_commands(srf_nav::Pose2{1.0, 2.5, 0.0}, srf_nav::Velocity{}, straight, costmap, 0.05).linear > 0.05);
  srf_engine::Node back(context, "rpp_cusp_host", {{"FollowPath.allow_reversing", true}, {"FollowPath.use_rotate_to_heading", false}});
  srf_nav::RegulatedPurePursuitController reversing;
  reversing.configure(back, "FollowPath");
  std::vector<srf_nav::Pose2> cusp;  // 2.0 까지 갔다가 뒤로 1.0 까지
  for (int index = 0; index <= 20; ++index) cusp.push_back(srf_nav::Pose2{1.0 + 0.05 * index, 2.5, 0.0});
  for (int index = 19; index >= 0; --index) cusp.push_back(srf_nav::Pose2{1.0 + 0.05 * index, 2.5, 0.0});
  const std::vector<srf_nav::Pose2> ahead(cusp.begin() + 17, cusp.end());  // controller_server 는 지나온 곳을 잘라 준다
  CHECK(reversing.compute_velocity_commands(srf_nav::Pose2{1.85, 2.5, 0.0}, srf_nav::Velocity{}, ahead, costmap, 0.05).linear > 0.01);
}

SRF_TEST(nav2_rpp_allow_reversing_drives_backward_to_a_carrot_behind) {
  srf_engine::Context context;
  srf_engine::Node node(context, "rpp_reverse_host",
                        {{"FollowPath.allow_reversing", true}, {"FollowPath.use_rotate_to_heading", false}});
  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);
  std::vector<srf_nav::Pose2> path;  // the path goes straight back behind the robot (robot at x = 2.5 facing +x)
  for (int index = 0; index <= 20; ++index) path.push_back(srf_nav::Pose2{2.5 - 0.05 * index, 2.5, 0.0});
  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "FollowPath");
  const auto back = rpp.compute_velocity_commands(srf_nav::Pose2{2.5, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK(back.linear < 0.0);  // backs up instead of turning around
  CHECK_NEAR(0.0, back.angular, 1e-6);

  srf_engine::Node plain(context, "rpp_plain_host");  // defaults: no reversing, rotate to heading
  srf_nav::RegulatedPurePursuitController turner;
  turner.configure(plain, "FollowPath");
  const auto turn = turner.compute_velocity_commands(srf_nav::Pose2{2.5, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK_NEAR(0.0, turn.linear, 1e-9);  // rotates in place first
  CHECK(std::abs(turn.angular) > 0.0);

  // both on: like nav2, rotate to heading wins and reversing is off
  srf_engine::Node both(context, "rpp_both_host", {{"FollowPath.allow_reversing", true}, {"FollowPath.use_rotate_to_heading", true}});
  srf_nav::RegulatedPurePursuitController mixed;
  mixed.configure(both, "FollowPath");
  CHECK_NEAR(0.0, mixed.compute_velocity_commands(srf_nav::Pose2{2.5, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05).linear, 1e-9);
}

SRF_TEST(nav2_rotation_shim_rotates_then_delegates) {
  srf_engine::Context context;
  srf_engine::Node node(context, "shim_host");
  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);

  constexpr double kPi = 3.14159265358979323846;
  std::vector<srf_nav::Pose2> path;
  for (int index = 0; index <= 10; ++index) {
    path.push_back(srf_nav::Pose2{0.0, 0.1 * index, kPi / 2.0});
  }

  srf_nav::RotationShimController shim;
  shim.configure(node, "FollowPath");
  const auto rotate = shim.compute_velocity_commands(srf_nav::Pose2{0.0, 0.0, 0.0},
                                                     srf_nav::Velocity{}, path, costmap, 0.05);
  CHECK_NEAR(0.0, rotate.linear, 1e-12);
  CHECK(rotate.angular > 0.0);
  CHECK(rotate.angular <= 3.2 * 0.05 + 1e-9);

  const auto delegated = shim.compute_velocity_commands(
      srf_nav::Pose2{0.0, 0.0, kPi / 2.0}, srf_nav::Velocity{}, path,
      costmap, 0.05);
  CHECK(delegated.linear > 0.0);

  // 회전에 들어간 뒤에는 angular_disengage_threshold(22.5도)까지만 기다린다.
  shim.compute_velocity_commands(srf_nav::Pose2{0.0, 0.0, 0.0},
                                 srf_nav::Velocity{}, path, costmap, 0.05);
  const auto hysteresis = shim.compute_velocity_commands(
      srf_nav::Pose2{0.0, 0.0, kPi / 2.0 - 0.5}, srf_nav::Velocity{}, path,
      costmap, 0.05);
  CHECK_NEAR(0.0, hysteresis.linear, 1e-12);
  CHECK(hysteresis.angular > 0.0);
}

SRF_TEST(nav2_footprint_parses_and_checks_corners) {
  // TurtleBot3 Waffle 몸: 원점(바퀴 축)이 앞쪽이라 뒤로 0.197, 앞으로 0.069
  const std::string text = "[[0.069, 0.133], [0.069, -0.133], [-0.197, -0.133], [-0.197, 0.133]]";
  const auto footprint = srf_nav::make_footprint_from_string(text);
  CHECK(footprint.has_value());
  CHECK_EQ(std::size_t{4}, footprint->size());
  CHECK_NEAR(-0.197, (*footprint)[2].x, 1e-12);
  CHECK(!srf_nav::make_footprint_from_string("[[0.1, 0.1], [0.1, -0.1]]").has_value());  // 점 2개
  CHECK(!srf_nav::make_footprint_from_string("[[0.1, 0.1, 0.0], [0.1, -0.1], [-0.1, 0.0]]").has_value());
  CHECK(!srf_nav::make_footprint_from_string("[[0.1, x], [0.1, -0.1], [-0.1, 0.0]]").has_value());

  srf_engine::Context context;
  srf_engine::Node map_source(context, "map_source");
  map_source.publish("map", make_map(), srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode with_footprint(context, "global_costmap",
                                    {{"robot_radius", 0.11}, {"footprint", text}, {"inflation_radius", 0.3}});
  CHECK_NEAR(0.069, with_footprint.get_inscribed_radius(), 1e-9);
  CHECK_NEAR(std::hypot(0.197, 0.133), with_footprint.get_circumscribed_radius(), 1e-9);
  CHECK(wait_until([&] { return with_footprint.costmap() != nullptr; }));
  CHECK_EQ(std::size_t{4}, with_footprint.costmap()->footprint.size());
  srf_nav::CostmapNode radius_only(context, "radius_costmap", {{"robot_radius", 0.11}});
  CHECK(radius_only.get_robot_footprint().empty());
  CHECK_NEAR(0.11, radius_only.get_inscribed_radius(), 1e-12);
  CHECK_NEAR(0.11, radius_only.get_circumscribed_radius(), 1e-12);

  // 중심은 비었는데 왼쪽 뒤 꼭짓점이 0.1 rad 돌면 닿는 칸에 벽 하나
  srf_nav::Costmap costmap(0.05, 100, 100, 0.0, 0.0);
  costmap.footprint = *footprint;
  const auto wall = costmap.world_to_map(2.5 - 0.197 * std::cos(0.1) - 0.133 * std::sin(0.1),
                                         2.5 - 0.197 * std::sin(0.1) + 0.133 * std::cos(0.1));
  CHECK(wall.has_value());
  costmap.set_cost(wall->first, wall->second, srf_nav::LETHAL_OBSTACLE);
  CHECK_EQ(srf_nav::FREE_SPACE, costmap.cost_at(2.5, 2.5));
  CHECK(costmap.footprint_cost(2.5, 2.5, 0.0) < srf_nav::LETHAL_OBSTACLE);
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, costmap.footprint_cost(2.5, 2.5, 0.1));
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, costmap.footprint_cost(0.05, 2.5, 0.0));  // 꼭짓점이 지도 밖

  // 제자리 회전(rotation shim): footprint 가 있으면 뒤 꼭짓점이 쓸고 가는 칸을 보고 멈춘다, 원이면 그대로 돈다
  constexpr double kPi = 3.14159265358979323846;
  std::vector<srf_nav::Pose2> path;
  for (int index = 0; index <= 10; ++index) {
    path.push_back(srf_nav::Pose2{2.5, 2.5 + 0.1 * index, kPi / 2.0});
  }
  srf_engine::Node node(context, "shim_host");
  srf_nav::RotationShimController shim;
  shim.configure(node, "FollowPath");
  CHECK_THROWS_AS(shim.compute_velocity_commands(srf_nav::Pose2{2.5, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05),
                  srf_nav::ControllerError);
  costmap.footprint.clear();
  CHECK(shim.compute_velocity_commands(srf_nav::Pose2{2.5, 2.5, 0.0}, srf_nav::Velocity{}, path, costmap, 0.05).angular >
        0.0);
}

static void run_nav2_bt_navigator_drives_and_cancels(std::vector<srf_engine::Remapping> remappings = {}) {
  srf_engine::Context::Options options;
  options.remappings = std::move(remappings);
  srf_engine::Context context(options);
  srf_nav::CostmapNode global(
      context, "global_costmap",
      {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}},
       {"robot_radius", 0.1},
       {"inflation_radius", 0.3},
       {"cost_scaling_factor", 3.0}});
  srf_nav::CostmapNode local(
      context, "local_costmap",
      {{"global_frame", "odom"},
       {"robot_base_frame", "base_footprint"},
       {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}},
       {"rolling_window", true},
       {"width", 2.0},
       {"height", 2.0},
       {"resolution", kMapResolution},
       {"obstacle_max_range", 2.5},
       {"raytrace_max_range", 3.0}});
  srf_nav::PlannerServerNode planner(context, global, "planner_server",
                                            {{"planner_plugins", std::vector<std::string>{"GridBased"}}});
  srf_nav::ControllerServerNode controller(
      context, local, "controller_server",
      {{"controller_plugins", std::vector<std::string>{"FollowPath"}},
       {"cmd_vel_topic", "cmd_vel_nav"},
       {"controller_frequency", 20.0},
       {"max_linear_accel", 0.0},
       {"max_angular_accel", 0.0}});
  srf_nav::BehaviorServerNode behavior(context);
  srf_nav::BtNavigatorNode bt(
      context, "bt_navigator",
      {{"replanning_period", 10.0}, {"number_of_recoveries", 1}});

  srf_engine::Node monitor(context, "monitor");
  std::atomic<double> linear{0.0};
  std::atomic<double> angular{0.0};
  std::atomic<bool> got_plan{false};
  std::atomic<int> plan_poses{0};
  std::atomic<int> local_plan_poses{0};
  std::atomic<bool> got_costmap{false};
  std::atomic<bool> got_local_costmap{false};
  std::mutex status_mutex;
  std::string last_status;

  monitor.subscribe<srf_engine::msgs::Twist>(
      "cmd_vel_nav",
      [&](const srf_engine::msgs::Twist& message) {
        linear.store(message.linear.x);
        angular.store(message.angular.z);
      },
      srf_engine::QOS_COMMAND);
  monitor.subscribe<srf_engine::msgs::Path>("plan", [&](const srf_engine::msgs::Path& message) {
    got_plan.store(true);
    plan_poses.store(static_cast<int>(message.poses.size()));
  });
  monitor.subscribe<srf_engine::msgs::Path>("local_plan", [&](const srf_engine::msgs::Path& message) {
    local_plan_poses.store(static_cast<int>(message.poses.size()));
  });
  monitor.subscribe<srf_engine::msgs::OccupancyGrid>("global_costmap/costmap",
                                                [&](const srf_engine::msgs::OccupancyGrid& message) {
                                                  got_costmap.store(message.info.width > 0);
                                                });
  monitor.subscribe<srf_engine::msgs::OccupancyGrid>("local_costmap/costmap",
                                                [&](const srf_engine::msgs::OccupancyGrid& message) {
                                                  got_local_costmap.store(message.info.width > 0);
                                                });
  monitor.subscribe<srf_engine::msgs::String>("goal_status", [&](const srf_engine::msgs::String& message) {
    std::lock_guard<std::mutex> lock(status_mutex);
    last_status = message.data;
  });

  srf_engine::Node sim(context, "sim");
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  srf_tf::TransformBroadcaster dynamic_tf(sim);
  sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
  static_tf.send_transform(transform("map", "odom", 0.0, 0.0, 0.0));
  dynamic_tf.send_transform(transform("odom", "base_footprint", 0.3, 1.2, 0.0));

  CHECK(wait_until([&] { return got_costmap.load(); }, 2.0));
  CHECK(wait_until([&] { return got_local_costmap.load(); }, 2.0));
  CHECK_EQ(0, local_plan_poses.load());

  srf_engine::msgs::PoseStamped goal;
  goal.header = srf_engine::msgs::Header{sim.now(), "map"};
  goal.pose.position = {2.5, 1.2, 0.0};
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal,
                      srf_nav::NavigateToPoseFeedback,
                      srf_nav::NavigateToPoseResult>
      nav_client(context, srf_nav::NAVIGATE_TO_POSE_ACTION);
  const auto handle = nav_client.send_goal(srf_nav::NavigateToPoseGoal{goal, ""});
  CHECK(handle->accepted());
  CHECK(wait_until([&] { return std::abs(linear.load()) > 0.01; }, 3.0));
  CHECK(std::abs(angular.load()) < 2.0);
  CHECK(wait_until([&] { return got_plan.load() && plan_poses.load() > 2; }, 2.0));
  CHECK(wait_until([&] { return local_plan_poses.load() > 0; }, 2.0));

  CHECK(handle->cancel());
  CHECK(wait_until(
      [&] {
        std::lock_guard<std::mutex> lock(status_mutex);
        return last_status == "canceled";
      },
      2.0));
  CHECK(wait_until([&] { return std::abs(linear.load()) < 1e-9; }, 2.0));
  CHECK(wait_until([&] { return plan_poses.load() == 0; }, 2.0));  // 취소하면 그려 둔 경로도 지운다

  // 미리보기 경로는 달리는 목표가 아니라 취소할 것이 없다: 목표 0 개로 계획하면 지워진다
  CHECK(planner.compute_path(srf_nav::ComputePathToPoseGoal{goal, {}, "", false}).error_code == srf_nav::ComputePathToPoseResult::NONE);
  CHECK(wait_until([&] { return plan_poses.load() > 2; }, 2.0));
  (void)planner.compute_path_through_poses({});
  CHECK(wait_until([&] { return plan_poses.load() == 0; }, 2.0));

  srf_engine::ActionClient<srf_nav::NavigateThroughPosesGoal,
                      srf_nav::NavigateThroughPosesFeedback,
                      srf_nav::NavigateThroughPosesResult>
      through_client(context, srf_nav::NAVIGATE_THROUGH_POSES_ACTION);
  srf_nav::NavigateThroughPosesGoal through_goal;
  through_goal.poses.push_back(goal);
  srf_engine::msgs::PoseStamped second;
  second.header = goal.header;
  second.pose.position = {2.5, 2.0, 0.0};
  through_goal.poses.push_back(second);
  plan_poses.store(0);
  {
    std::lock_guard<std::mutex> lock(status_mutex);
    last_status.clear();
  }
  const auto through = through_client.send_goal(through_goal);
  CHECK(through->accepted());
  CHECK(wait_until([&] { return std::abs(linear.load()) > 0.01; }, 3.0));
  CHECK(wait_until([&] { return plan_poses.load() > 4; }, 2.0));
  CHECK(through->cancel());
  CHECK(wait_until(
      [&] {
        std::lock_guard<std::mutex> lock(status_mutex);
        return last_status == "canceled";
      },
      2.0));
  CHECK(wait_until([&] { return std::abs(linear.load()) < 1e-9; }, 2.0));

  // 달리는 중에 제어기를 바꾸면 (set_plugin) 목표를 그대로 두고 새 것으로 달린다: DWB 의 속도 상한 (0.1) 이 바로 걸린다
  const auto swapped = nav_client.send_goal(srf_nav::NavigateToPoseGoal{goal, ""});
  CHECK(wait_until([&] { return linear.load() > 0.15; }, 3.0));
  (void)monitor.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("controller_server/set_plugin", {"dwb_core::DWBLocalPlanner"});
  controller.set_parameter("DWBLocalPlanner.max_vel_x", 0.1);
  CHECK(wait_until([&] { return linear.load() > 0.01 && linear.load() < 0.101; }, 2.0));
  CHECK(swapped->status() == srf_engine::GoalStatus::Accepted);
  (void)monitor.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("controller_server/set_plugin", {"FollowPath"});
  CHECK(wait_until([&] { return linear.load() > 0.15; }, 2.0));
  CHECK(swapped->cancel());
  CHECK(wait_until([&] { return std::abs(linear.load()) < 1e-9; }, 2.0));

  // 달리는 중에 목표 둘이 연달아 오면: 가운데 것은 밀려나고 마지막 것만 달린다 (가운데 것이 끝까지 가면 안 된다)
  const auto first = nav_client.send_goal(srf_nav::NavigateToPoseGoal{goal, ""});
  CHECK(wait_until([&] { return std::abs(linear.load()) > 0.01; }, 3.0));
  const auto middle = nav_client.send_goal(srf_nav::NavigateToPoseGoal{second, ""});
  const auto last = nav_client.send_goal(srf_nav::NavigateToPoseGoal{goal, ""});
  CHECK(wait_until([&] { return first->status() != srf_engine::GoalStatus::Accepted; }, 2.0));
  CHECK(wait_until([&] { return middle->status() != srf_engine::GoalStatus::Accepted; }, 2.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(last->status() == srf_engine::GoalStatus::Accepted);
  CHECK(last->cancel());
  CHECK(wait_until([&] { return last->status() != srf_engine::GoalStatus::Accepted; }, 2.0));
  CHECK(wait_until([&] { return std::abs(linear.load()) < 1e-9; }, 2.0));
}

// navigate_through_poses: 경로가 막히면 (is_path_valid) 남은 목표로 다시 계획하고, 길이 없으면 세운다. 매개변수가 꺼져 있으면 (기본) 처음 경로 그대로
SRF_TEST(nav2_navigate_through_poses_replans_when_blocked) {
  for (const bool enabled : {true, false}) {
    srf_engine::Context context;
    srf_nav::CostmapNode global(context, "global_costmap",
                                {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}}, {"robot_radius", 0.1}, {"inflation_radius", 0.2}});
    srf_nav::CostmapNode local(context, "local_costmap",
                               {{"global_frame", "odom"}, {"plugins", std::vector<std::string>{"inflation_layer"}}, {"rolling_window", true}, {"width", 1.0}, {"height", 1.0}, {"resolution", kMapResolution}});
    srf_nav::PlannerServerNode planner(context, global);
    srf_nav::ControllerServerNode controller(context, local, "controller_server", {{"cmd_vel_topic", "cmd_vel_nav"}, {"movement_time_allowance", 60.0},
                                                                                        {"failure_tolerance", 5.0}});  // 로봇을 옮겨 놓는 순간 local 창 밖이라 막힌 것으로 본다
    srf_nav::BtNavigatorNode bt(context, "bt_navigator", {{"replanning_period", 0.2}, {"replan_through_poses", enabled}});
    srf_engine::Node sim(context, "sim");
    std::mutex mutex;
    srf_engine::msgs::Path plan;  // bt_navigator 가 이은 것까지 — 마지막 것
    int plans = 0;
    std::atomic<double> linear{0.0};
    sim.subscribe<srf_engine::msgs::Path>("plan", [&](const srf_engine::msgs::Path& p) {
      std::lock_guard<std::mutex> lock(mutex);
      plan = p, ++plans;
    });
    sim.subscribe<srf_engine::msgs::Twist>("cmd_vel_nav", [&](const srf_engine::msgs::Twist& t) { linear.store(t.linear.x); }, srf_engine::QOS_COMMAND);
    const auto count = [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return plans;
    };
    const auto passes = [&](const auto& ok) {  // 마지막 목표까지 이어진 경로의 모든 점이 ok
      std::lock_guard<std::mutex> lock(mutex);
      if (plan.poses.empty() || std::abs(plan.poses.back().pose.position.y - 2.4) > 1e-6) return false;
      return std::all_of(plan.poses.begin(), plan.poses.end(), [&](const auto& p) { return ok(p.pose.position.x, p.pose.position.y); });
    };
    const auto block = [](srf_engine::msgs::OccupancyGrid map, double x0, double y0, double x1, double y1) {
      for (int j = static_cast<int>(y0 / kMapResolution); j < static_cast<int>(y1 / kMapResolution); ++j)
        for (int i = static_cast<int>(x0 / kMapResolution); i < static_cast<int>(x1 / kMapResolution); ++i) map.data[static_cast<std::size_t>(j) * kMapWidth + i] = 100;
      return map;
    };
    srf_tf::StaticTransformBroadcaster static_tf(sim);
    srf_tf::TransformBroadcaster dynamic_tf(sim);
    static_tf.send_transform(transform("map", "odom", 0.0, 0.0, 0.0));
    dynamic_tf.send_transform(transform("odom", "base_footprint", 0.3, 1.0, 0.0));
    sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
    CHECK(wait_until([&] { return global.costmap() && local.costmap(); }));

    srf_nav::NavigateThroughPosesGoal goal;
    for (const double y : {1.0, 2.4}) {
      srf_engine::msgs::PoseStamped pose;
      pose.header = srf_engine::msgs::Header{sim.now(), "map"};
      pose.pose.position = {2.5, y, 0.0};
      goal.poses.push_back(pose);
    }
    srf_engine::ActionClient<srf_nav::NavigateThroughPosesGoal, srf_nav::NavigateThroughPosesFeedback, srf_nav::NavigateThroughPosesResult> client(
        context, srf_nav::NAVIGATE_THROUGH_POSES_ACTION);
    const auto handle = client.send_goal(goal);
    const auto running = [&] { return handle->status() == srf_engine::GoalStatus::Accepted; };
    CHECK(wait_until([&] { return linear.load() > 0.01; }));
    CHECK(passes([](double, double) { return true; }));
    const int first = count();
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    CHECK_EQ(first, count());  // 막히지 않았으면 경로를 바꾸지 않는다

    // 틈 (x 1.0, y 0.9 ~ 1.5) 의 아래쪽을 상자가 막는다 → 위쪽으로 돌아가는 경로
    const auto half = block(make_map(), 0.9, 0.9, 1.1, 1.15);
    sim.publish("map", half, srf_engine::QOS_LATCHED);
    const auto around = [](double x, double y) { return std::abs(x - 1.0) > 0.08 || y > 1.2; };
    if (!enabled) {
      std::this_thread::sleep_for(std::chrono::milliseconds(700));
      CHECK_EQ(first, count());
      CHECK(running());
      CHECK(handle->cancel());
      continue;
    }
    CHECK(wait_until([&] { return passes(around); }));
    CHECK(running());

    // 첫 목표를 지난 뒤 막히면 그 목표로 되돌아가지 않는다
    dynamic_tf.send_transform(transform("odom", "base_footprint", 2.5, 1.2, 1.57));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    sim.publish("map", block(half, 2.3, 1.7, 2.7, 1.9), srf_engine::QOS_LATCHED);
    CHECK(wait_until([&] { return passes([](double x, double y) { return y > 1.1 && (y < 1.65 || y > 1.95 || std::abs(x - 2.5) > 0.2); }); }));
    CHECK(running());

    // 길이 하나도 없다 → 서고 실패로 끝난다
    sim.publish("map", block(half, 0.0, 1.7, 4.0, 1.9), srf_engine::QOS_LATCHED);
    CHECK(wait_until([&] { return !running(); }));
    const auto result = handle->result(1.0);
    const auto* r = std::any_cast<srf_nav::NavigateThroughPosesResult>(&result.result);
    CHECK(r != nullptr && r->error_code != srf_nav::NavigateThroughPosesResult::NONE);
    CHECK(wait_until([&] { return std::abs(linear.load()) < 1e-9; }));

    // 가운데 목표 자리가 막혔다 → 매 주기 다시 계획하며 서 있지 않고 실패로 끝난다
    sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    goal.poses.front().pose.position = {3.2, 1.2, 0.0};
    const auto again = client.send_goal(goal);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(again->status() == srf_engine::GoalStatus::Accepted);
    sim.publish("map", block(make_map(), 3.1, 1.1, 3.3, 1.3), srf_engine::QOS_LATCHED);
    CHECK(wait_until([&] { return again->status() != srf_engine::GoalStatus::Accepted; }));

    // 벽 옆 (몸 반지름보다 가까운 7 cm) 의 가운데 목표: 계획이 받아 준 자리라 막힌 것이 아니다
    sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    goal.poses.front().pose.position = {1.12, 2.0, 0.0};
    const auto beside = client.send_goal(goal);
    std::this_thread::sleep_for(std::chrono::milliseconds(900));
    CHECK(beside->status() == srf_engine::GoalStatus::Accepted);
    CHECK(beside->cancel());
  }
}

SRF_TEST(nav2_bt_navigator_drives_and_cancels) { run_nav2_bt_navigator_drives_and_cancels(); }
// 노드의 액션 이름을 바꿔도 서버 · 클라이언트가 같이 바뀌어 그대로 돈다 (Context::Options::remappings)
SRF_TEST(nav2_bt_navigator_drives_and_cancels_remapped) {
  run_nav2_bt_navigator_drives_and_cancels({{srf_nav::COMPUTE_PATH_TO_POSE_ACTION, "robot1/plan"},
       {srf_nav::FOLLOW_PATH_ACTION, "robot1/follow"},
       {srf_nav::SPIN_ACTION, "robot1/spin"},
       {srf_nav::BACKUP_ACTION, "robot1/backup"},
       {srf_nav::WAIT_ACTION, "robot1/wait"}});
}
