// ROS 2 parameter rule: tuning values set through <node>/set_parameters take effect at once, wiring values are read-only.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

namespace rcl = srf_engine::msgs::rcl_interfaces;

template <class Predicate>
bool eventually(Predicate predicate, double seconds = 3.0) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(seconds * 1000));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

rcl::Parameter double_param(const std::string& name, double value) {
  rcl::Parameter p;
  p.name = name;
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = value;
  return p;
}

rcl::Parameter string_param(const std::string& name, const std::string& value) {
  rcl::Parameter p;
  p.name = name;
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = value;
  return p;
}

rcl::SetParametersResponse set(srf_engine::Node& client, const std::string& node, std::vector<rcl::Parameter> parameters) {
  rcl::SetParametersRequest request;
  request.parameters = std::move(parameters);
  return client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>(node + "/set_parameters", request);
}

bool rejected_read_only(const rcl::SetParametersResponse& response) {
  return response.results.size() == 1 && !response.results[0].successful &&
         response.results[0].reason.find("읽기 전용") != std::string::npos;
}

bool has_timer_period(srf_engine::Context& context, double period) {
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - period) < 1e-9) return true;
  return false;
}

}  // namespace

SRF_TEST(nav_collision_monitor_polygon_radius_is_live_and_topics_are_read_only) {
  srf_engine::Context context;
  srf_nav::CollisionMonitorNode monitor(
      context, "collision_monitor",
      {{"polygons", std::vector<std::string>{"Circle"}},
       {"Circle.type", std::string("circle")},
       {"Circle.radius", 0.3},
       {"Circle.min_points", std::int64_t{1}}});
  srf_engine::Node sim(context, "sim");
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  srf_engine::msgs::TransformStamped laser;
  laser.header = srf_engine::msgs::Header{1.0, "base_footprint"};
  laser.child_frame_id = "laser";
  laser.transform.rotation = srf_engine::math::from_yaw(0.0);
  static_tf.send_transform(laser);
  std::atomic<double> out{std::numeric_limits<double>::quiet_NaN()};
  sim.subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& twist) { out.store(twist.linear.x); },
                                         srf_engine::QOS_COMMAND);
  srf_engine::msgs::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.angle_increment = 0.1;
  scan.range_max = 5.0;
  scan.ranges = {0.5F};  // 0.5 m 앞에 점 하나
  const auto drive = [&] {
    out.store(std::numeric_limits<double>::quiet_NaN());
    scan.header.stamp = sim.now();
    sim.publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    srf_engine::msgs::Twist command;
    command.linear.x = 0.2;
    sim.publish("cmd_vel_mux", command, srf_engine::QOS_COMMAND);
  };
  // 반경 0.3: 0.5 m 점은 밖 → 그대로 나간다 (TF 가 들어올 때까지 다시 보낸다)
  CHECK(eventually([&] {
    drive();
    return eventually([&] { return std::abs(out.load() - 0.2) < 1e-9; }, 0.3);
  }));
  // 반경 0.6 으로 바꾸면 다음 명령부터 멈춘다
  const auto changed = set(sim, monitor.name(), {double_param("Circle.radius", 0.6)});
  CHECK(!changed.results.empty() && changed.results[0].successful);
  drive();
  CHECK(eventually([&] { return out.load() == 0.0; }));
  // 구독을 켤 때 정한 토픽은 읽기 전용
  CHECK(rejected_read_only(set(sim, monitor.name(), {string_param("cmd_vel_in_topic", "other")})));
}

SRF_TEST(nav_costmap_inflation_rebuilds_now_and_update_frequency_rebuilds_timer) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  srf_engine::msgs::OccupancyGrid map;
  map.header = srf_engine::msgs::Header{0.0, "map"};
  map.info.resolution = 0.05;
  map.info.width = 40;
  map.info.height = 40;
  map.data.assign(40 * 40, 0);
  map.data[20 * 40 + 20] = 100;  // 가운데 벽 한 칸
  sim.publish("map", map, srf_engine::QOS_LATCHED);
  srf_nav::CostmapNode global(context, "global_costmap",
                              {{"robot_radius", 0.05}, {"inflation_radius", 0.2}, {"cost_scaling_factor", 3.0}});
  CHECK(eventually([&] { return global.costmap() != nullptr; }));
  const auto before = global.costmap();
  CHECK(before != nullptr && before->cost(20, 30) == 0);  // 0.5 m 떨어진 칸은 팽창 밖
  // 정적 지도만이면 새 지도가 오지 않아도 바로 다시 칠한다
  const auto changed = set(sim, global.name(), {double_param("inflation_radius", 0.8)});
  CHECK(!changed.results.empty() && changed.results[0].successful);
  CHECK(eventually([&] {
    const auto now = global.costmap();
    return now != nullptr && now->cost(20, 30) > 0;
  }));
  CHECK(rejected_read_only(set(sim, global.name(), {string_param("map_topic", "other")})));

  srf_nav::CostmapNode local(context, "local_costmap",
                             {{"global_frame", std::string("odom")},
                              {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}},
                              {"rolling_window", true},
                              {"update_frequency", 5.0}});
  CHECK(has_timer_period(context, 0.2));
  const auto rate = set(sim, local.name(), {double_param("update_frequency", 8.0)});
  CHECK(!rate.results.empty() && rate.results[0].successful);
  CHECK(has_timer_period(context, 0.125));
  CHECK(!has_timer_period(context, 0.2));
}

SRF_TEST(nav_controller_server_frequency_rebuilds_tick_timer_and_plugins_are_read_only) {
  srf_engine::Context context;
  srf_engine::Node client(context, "client");
  srf_nav::CostmapNode local(context, "local_costmap",
                             {{"global_frame", std::string("odom")},
                              {"plugins", std::vector<std::string>{"obstacle_layer"}},
                              {"rolling_window", true},
                              {"update_frequency", 4.0}});
  srf_nav::ControllerServerNode controller(context, local, "controller_server", {{"controller_frequency", 20.0}});
  CHECK(has_timer_period(context, 0.05));
  const auto rate = set(client, controller.name(), {double_param("controller_frequency", 10.0)});
  CHECK(!rate.results.empty() && rate.results[0].successful);
  CHECK(has_timer_period(context, 0.1));
  CHECK(!has_timer_period(context, 0.05));
  CHECK(rejected_read_only(set(client, controller.name(), {string_param("odom_topic", "other")})));
  rcl::Parameter plugins;
  plugins.name = "controller_plugins";
  plugins.value.type = static_cast<std::uint8_t>(rcl::ParameterType::StringArray);
  plugins.value.string_array_value = {"Other"};
  CHECK(rejected_read_only(set(client, controller.name(), {plugins})));
}

// <노드>/list_plugins: loaded = *_plugins 의 id 와 그 type · 설명, available = registry 의 모든 이름 (고르기는 파라미터 그대로)
SRF_TEST(nav_servers_list_plugins_by_service) {
  srf_engine::Context context;
  srf_engine::Node client(context, "client");
  srf_nav::CostmapNode costmap(context, "costmap", {{"plugins", std::vector<std::string>{"obstacle_layer"}}, {"rolling_window", true}});
  srf_nav::PlannerServerNode planner(context, costmap, "planner_server",
                                     {{"planner_plugins", std::vector<std::string>{"GridBased", "Theta"}},
                                      {"Theta.plugin", "nav2_theta_star_planner::ThetaStarPlanner"}});
  srf_nav::ControllerServerNode controller(context, costmap, "controller_server",
                                           {{"FollowPath.plugin", "dwb_core::DWBLocalPlanner"}});
  const auto list = [&](const std::string& node) {
    return srf_engine::Json::parse(client.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(node + "/list_plugins", {}).data)
        .value_or(srf_engine::Json::object());
  };
  const auto check = [&](const srf_engine::Json& json, const std::map<std::string, std::string>& loaded, const std::vector<std::string>& builtin) {
    CHECK_EQ(loaded.size(), json["loaded"].as_array().size());
    for (const auto& item : json["loaded"].as_array()) {
      CHECK(loaded.count(item["id"].as_string()) == 1);
      CHECK_EQ(loaded.at(item["id"].as_string()), item["type"].as_string());
      CHECK(!item["description"].as_string().empty());
    }
    std::vector<std::string> available;
    for (const auto& item : json["available"].as_array()) {
      available.push_back(item["type"].as_string());
      CHECK(!item["description"].as_string().empty());
    }
    CHECK(available == builtin);
  };
  check(list("planner_server"),
        {{"GridBased", "nav2_navfn_planner::NavfnPlanner"}, {"Theta", "nav2_theta_star_planner::ThetaStarPlanner"}},
        srf_nav::builtin_planners().names());
  check(list("controller_server"), {{"FollowPath", "dwb_core::DWBLocalPlanner"}}, srf_nav::builtin_controllers().names());
  for (const char* old : {"planner_server/list_algorithms", "controller_server/list_algorithms"}) CHECK(!context.services().has_service(old));  // 옛 이름은 없다
}


// 속도 토픽을 끄면 0 을 한 번 내고 멎는다. 켜면 다시 낸다
SRF_TEST(nav_velocity_topic_stops_with_one_zero) {
  srf_engine::Context context;
  srf_nav::VelocitySmootherNode smoother(context, "velocity_smoother");
  srf_engine::Node io(context, "io");
  std::mutex mutex;
  std::vector<double> out;
  auto sub = io.subscribe<srf_engine::msgs::Twist>("cmd_vel_smoothed", [&](const srf_engine::msgs::Twist& m) { std::lock_guard<std::mutex> lock(mutex); out.push_back(m.linear.x); }, srf_engine::QOS_KEEP_ALL);
  const auto last = [&] { std::lock_guard<std::mutex> lock(mutex); return out.empty() ? 0.0 : out.back(); };
  const auto drive = [&] { srf_engine::msgs::Twist twist; twist.linear.x = 0.2; io.publish("cmd_vel_mux", twist); };
  CHECK(eventually([&] { drive(); return last() > 0.1; }));
  smoother.set_parameter("enable_cmd_vel", false);
  CHECK(eventually([&] { return last() == 0.0; }));
  const auto count = [&] { std::lock_guard<std::mutex> lock(mutex); return out.size(); };
  const auto stopped = count();
  for (int i = 0; i < 20; ++i) drive(), std::this_thread::sleep_for(std::chrono::milliseconds(10));
  CHECK_EQ(stopped, count());
  smoother.set_parameter("enable_cmd_vel", true);
  CHECK(eventually([&] { drive(); return last() > 0.1; }));
}
