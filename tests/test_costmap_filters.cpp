// costmap filters (keepout_filter, speed_filter from map_markers zones) and switching the costmap topic off.
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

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
