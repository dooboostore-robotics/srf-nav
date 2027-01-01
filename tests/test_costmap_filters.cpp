// costmap filters (keepout_filter, speed_filter from map_markers zones) and switching the costmap topic off.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_engine/qos.hpp"

#include "test_framework.hpp"

namespace {

using srf_engine::msgs::MapMarkers;
using srf_engine::msgs::MapZone;

MapZone square(const std::string& name, const std::string& kind, double x0, double y0, double x1, double y1) {
  MapZone zone;
  zone.name = name;
  zone.kind = kind;
  zone.polygon = {{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}};
  return zone;
}

template <class F>
bool wait_until(F f, double seconds = 3.0) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (f()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return f();
}

}  // namespace

SRF_TEST(map_marker_costmap_keepout_and_speed_filter) {
  srf_engine::Context context;
  std::atomic<double> limit{-1.0};  // 콜백 스레드와 wait_until 이 같이 읽는다
  srf_engine::Node source(context, "source");
  srf_engine::msgs::OccupancyGrid grid;  // 5 x 5 m 빈 지도
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, 0);
  source.publish("map", grid, srf_engine::QOS_LATCHED);
  MapMarkers markers;
  markers.zones.push_back(square("wall_zone", "keepout", 1.0, 1.0, 2.0, 1.5));
  MapZone slow = square("slow", "speed", 3.0, 3.0, 4.5, 4.5);
  slow.properties = {{"speed_limit", "0.12"}};
  markers.zones.push_back(slow);
  source.publish("map_markers", markers, srf_engine::QOS_LATCHED);
  // 로봇이 느린 구역 안 (map → base_footprint)
  srf_engine::msgs::TFMessage tf;
  srf_engine::msgs::TransformStamped t;
  t.header = srf_engine::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {3.5, 3.5, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  source.publish("tf_static", tf, srf_engine::QOS_LATCHED);
  [[maybe_unused]] auto speed_subscription = source.subscribe<srf_nav::SpeedLimit>(
      "speed_limit", [&](const srf_nav::SpeedLimit& m) { limit.store(m.speed_limit); }, srf_engine::QOS_LATCHED);

  srf_nav::CostmapNode costmap(
      context, "global_costmap",
      {{"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "speed_filter"}},
       {"update_frequency", 20.0}});
  CHECK(wait_until([&] {
    const auto c = costmap.costmap();
    return c && c->cost_at(1.5, 1.25) == srf_nav::LETHAL_OBSTACLE;
  }));
  const auto c = costmap.costmap();
  CHECK(c->cost_at(0.5, 0.5) != srf_nav::LETHAL_OBSTACLE);  // 구역 밖은 그대로
  CHECK(wait_until([&] { return std::abs(limit.load() - 0.12) < 1e-9; }));
}

SRF_TEST(costmap_topic_can_be_switched_off_while_it_keeps_computing) {
  srf_engine::Context context;
  std::atomic<int> width{-1};  // 마지막으로 받은 costmap 격자의 가로 칸 (빈 격자면 0)
  srf_engine::Node source(context, "source");
  srf_engine::msgs::OccupancyGrid grid;
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, 0);
  source.publish("map", grid, srf_engine::QOS_LATCHED);
  [[maybe_unused]] auto subscription = source.subscribe<srf_engine::msgs::OccupancyGrid>(
      "global_costmap/costmap", [&](const srf_engine::msgs::OccupancyGrid& m) { width.store(static_cast<int>(m.info.width)); }, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode costmap(context, "global_costmap",
                                         {{"plugins", std::vector<std::string>{"static_layer"}}, {"update_frequency", 20.0}});
  CHECK(wait_until([&] { return width.load() == 100; }));
  // 끄면: 빈 격자를 한 번 내고, 그 뒤로는 계산이 계속 돌아도 내지 않는다 (계획이 쓰는 costmap() 은 그대로)
  costmap.set_parameter("enable_costmap", false);
  CHECK(wait_until([&] { return width.load() == 0; }));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(0, width.load());
  CHECK(costmap.costmap() != nullptr);
  costmap.set_parameter("enable_costmap", true);
  CHECK(wait_until([&] { return width.load() == 100; }));
}

SRF_TEST(costmap_denoise_removes_lone_cells_and_keeps_walls_and_small_boxes) {
  using srf_nav::LETHAL_OBSTACLE;
  srf_nav::Costmap noisy(0.05, 40, 40);
  noisy.set_cost(5, 5, LETHAL_OBSTACLE);                                      // 외톨이
  noisy.set_cost(0, 39, LETHAL_OBSTACLE);                                     // 구석의 외톨이
  noisy.set_cost(10, 10, LETHAL_OBSTACLE), noisy.set_cost(11, 11, LETHAL_OBSTACLE);  // 비스듬한 둘
  for (int i = 0; i < 20; ++i) noisy.set_cost(i, 20, LETHAL_OBSTACLE);         // 한 칸 두께 벽
  for (int k = 0; k < 4; ++k) noisy.set_cost(30 + k % 2, 30 + k / 2, LETHAL_OBSTACLE);  // 10 cm 상자
  noisy.set_cost(35, 5, srf_nav::NO_INFORMATION);
  const auto count = [](const srf_nav::Costmap& c) { return std::count(c.costs.begin(), c.costs.end(), LETHAL_OBSTACLE); };
  auto map = noisy;
  map.denoise(1, 8);
  CHECK(map.costs == noisy.costs);  // 1 이하는 그대로 (nav2)
  map.denoise(2, 8);
  CHECK_EQ(26, count(map));
  CHECK_EQ(srf_nav::FREE_SPACE, map.cost(5, 5));
  CHECK_EQ(srf_nav::FREE_SPACE, map.cost(0, 39));
  CHECK_EQ(srf_nav::NO_INFORMATION, map.cost(35, 5));
  map = noisy;
  map.denoise(2, 4);
  CHECK_EQ(24, count(map));  // 넷만 이으면 비스듬한 둘도 외톨이
  map = noisy;
  map.denoise(4, 8);
  CHECK_EQ(24, count(map));  // 딱 4 칸은 남는다
  map = noisy;
  map.denoise(5, 8);
  CHECK_EQ(20, count(map));  // 벽만
}

SRF_TEST(costmap_footprint_clearing_and_denoise_layer) {
  srf_engine::Context context;
  srf_engine::Node source(context, "source");
  srf_engine::msgs::OccupancyGrid grid;
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  grid.info.resolution = 0.05;
  grid.info.width = grid.info.height = 60;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(3600, 0);
  grid.data[30 * 60 + 29] = 100, grid.data[31 * 60 + 29] = 100;  // 지도의 벽이 발자국 안 (위치가 조금 틀린 때)
  source.publish("map", grid, srf_engine::QOS_LATCHED);
  srf_engine::msgs::TFMessage tf;
  srf_engine::msgs::TransformStamped t;
  t.header = srf_engine::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {1.525, 1.525, 0.0};
  t.transform.rotation.z = t.transform.rotation.w = std::sqrt(0.5);  // 90° 돌아 섰다: 몸의 앞 = map +y
  tf.transforms.push_back(t);
  source.publish("tf_static", tf, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode costmap(context, "local_costmap",
                               {{"plugins", std::vector<std::string>{"static_layer", "voxel_layer", "denoise_layer"}},
                                {"footprint", std::string("[[0.07, 0.13], [0.07, -0.13], [-0.2, -0.13], [-0.2, 0.13]]")},
                                {"point_cloud_sources", std::vector<std::string>{"points"}},
                                {"z_voxels", std::int64_t{0}},
                                {"update_frequency", 20.0}});
  const std::vector<std::array<float, 3>> points{
      {1.525F, 1.375F, 0.2F}, {1.575F, 1.375F, 0.2F},   // 자기 몸 위 (뒤 15 cm)
      {1.525F, 1.725F, 0.2F}, {1.525F, 1.775F, 0.2F},   // 몸 앞 20 cm 로 뻗은 팔: 발자국 밖
      {2.525F, 0.525F, 0.2F},                           // 빈 바닥의 헛칸 하나
  };
  const auto cloud = srf_engine::make_cloud(points, std::vector<std::array<std::uint8_t, 3>>(points.size(), {1, 1, 1}), "map", 0.0);
  const auto at = [&](double x, double y) { return costmap.costmap()->cost_at(x, y); };
  CHECK(wait_until([&] {
    source.publish("points", cloud, srf_engine::QOS_SENSOR_DATA);
    return costmap.costmap() && at(1.525, 1.725) == srf_nav::LETHAL_OBSTACLE;
  }));
  CHECK_EQ(srf_nav::FREE_SPACE, at(1.525, 1.375));
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, at(1.475, 1.525));  // 지도의 벽은 발자국 안이어도 남는다
  CHECK_EQ(srf_nav::FREE_SPACE, at(2.525, 0.525));
  srf_engine::msgs::rcl_interfaces::Parameter off;
  off.name = "voxel_layer.footprint_clearing_enabled";
  off.value.type = static_cast<std::uint8_t>(srf_engine::msgs::rcl_interfaces::ParameterType::Bool);
  off.value.bool_value = false;
  CHECK((source.call_service<srf_engine::msgs::rcl_interfaces::SetParametersRequest, srf_engine::msgs::rcl_interfaces::SetParametersResponse>("local_costmap/set_parameters", {{off}}).results.at(0).successful));
  CHECK(wait_until([&] { return at(1.525, 1.375) == srf_nav::LETHAL_OBSTACLE; }));
  // nav2 clear_entirely_<name>: what the sensors marked is forgotten, the walls of the map stay
  CHECK((source.call_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("local_costmap/clear_entirely_local_costmap", {}).success));
  CHECK_EQ(srf_nav::FREE_SPACE, at(1.525, 1.375));
  CHECK_EQ(srf_nav::FREE_SPACE, at(1.525, 1.725));
  CHECK_EQ(srf_nav::LETHAL_OBSTACLE, at(1.475, 1.525));
}

// A beam that ends on the robot itself (NaN, REP 117) did not see what is behind: an obstacle known there stays. A beam that meets nothing (inf) clears it
SRF_TEST(nav_costmap_keeps_what_is_behind_a_beam_that_did_not_measure) {
  srf_engine::Context context;
  srf_engine::Node source(context, "source");
  srf_nav::CostmapNode costmap(context, "local_costmap",
                               {{"global_frame", std::string("odom")}, {"plugins", std::vector<std::string>{"obstacle_layer"}}, {"rolling_window", true}, {"update_frequency", 20.0}});
  srf_engine::msgs::TFMessage tf;
  srf_engine::msgs::TransformStamped t;
  t.header.frame_id = "odom", t.child_frame_id = "base_footprint", t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  t.header.frame_id = "base_footprint", t.child_frame_id = "laser";
  tf.transforms.push_back(t);
  source.publish("tf_static", tf, srf_engine::QOS_LATCHED);
  srf_engine::msgs::LaserScan scan;
  scan.header.frame_id = "laser", scan.angle_increment = 0.1, scan.range_min = 0.1, scan.range_max = 5.0;
  const auto seen = [&](float range) {
    scan.ranges = {range};
    source.publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    return costmap.costmap() && costmap.costmap()->cost_at(1.02, 0.02) == srf_nav::LETHAL_OBSTACLE;
  };
  CHECK(wait_until([&] { return seen(1.02F); }));
  CHECK(!wait_until([&] { return !seen(std::numeric_limits<float>::quiet_NaN()); }, 1.0));
  CHECK(wait_until([&] { return !seen(std::numeric_limits<float>::infinity()); }));
}
