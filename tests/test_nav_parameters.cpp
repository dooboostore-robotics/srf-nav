// ROS 2 parameter rule: tuning values set through <node>/set_parameters take effect at once, wiring values are read-only.
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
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
         response.results[0].reason.find("read-only") != std::string::npos;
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

// A collision_monitor with its command, scan and answer. Points are in base_footprint
struct MonitorRig {
  srf_engine::Context context;
  srf_nav::CollisionMonitorNode monitor;
  srf_engine::Node sim{context, "sim"};
  srf_tf::StaticTransformBroadcaster static_tf{sim};
  std::mutex mutex;
  std::optional<srf_engine::msgs::Twist> out;
  std::string status;

  explicit MonitorRig(std::map<std::string, srf_engine::ParamValue> parameters) : monitor(context, "collision_monitor", std::move(parameters)) {
    srf_engine::msgs::TransformStamped laser;
    laser.header = srf_engine::msgs::Header{1.0, "base_footprint"}, laser.child_frame_id = "laser";
    static_tf.send_transform(laser);
    sim.subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& t) { std::lock_guard<std::mutex> lock(mutex); out = t; }, srf_engine::QOS_COMMAND);
    sim.subscribe<srf_engine::msgs::String>("collision_status", [this](const srf_engine::msgs::String& s) { std::lock_guard<std::mutex> lock(mutex); status = s.data; }, srf_engine::QOS_LATCHED);
  }
  ~MonitorRig() { sim.shutdown(); }
  // true when (x, y, turn) comes out for the command. A single point (px, py) is seen
  bool gives(double px, double py, std::array<double, 3> command, std::array<double, 3> want) {
    return eventually([&] {
      srf_engine::msgs::LaserScan scan;
      scan.header = {sim.now(), "laser"}, scan.angle_min = std::atan2(py, px), scan.angle_increment = 0.1, scan.range_max = 5.0;
      scan.ranges = {static_cast<float>(std::hypot(px, py))};
      sim.publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      { std::lock_guard<std::mutex> lock(mutex); out.reset(); }
      srf_engine::msgs::Twist twist;
      twist.linear.x = command[0], twist.linear.y = command[1], twist.angular.z = command[2];
      sim.publish("cmd_vel_mux", twist, srf_engine::QOS_COMMAND);
      return eventually([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return out && std::abs(out->linear.x - want[0]) < 1e-9 && std::abs(out->linear.y - want[1]) < 1e-9 && std::abs(out->angular.z - want[2]) < 1e-9;
      }, 0.2);
    }, 1.5);
  }
  std::string said() { std::lock_guard<std::mutex> lock(mutex); return status; }
};

// The front stop zone, and what a body of x -0.20 ... 0.06, y +-0.10 sweeps in the next 20 degrees of a turn, one zone per direction
std::map<std::string, srf_engine::ParamValue> turning_monitor() {
  using Points = std::vector<double>;
  std::map<std::string, srf_engine::ParamValue> p{
      {"polygons", std::vector<std::string>{"PolygonStop", "Turn"}},
      {"PolygonStop.points", Points{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}}, {"PolygonStop.min_points", std::int64_t{1}},
      {"Turn.type", std::string("velocity_polygon")}, {"Turn.action_type", std::string("stop")}, {"Turn.min_points", std::int64_t{1}},
      {"Turn.velocity_polygons", std::vector<std::string>{"left", "right", "other"}},
      {"Turn.left.points", Points{0.06, 0.10, 0.022, 0.115, -0.20, 0.10, -0.222, 0.026, -0.20, -0.10, -0.154, -0.163, 0.06, -0.10, 0.091, -0.074}},
      {"Turn.right.points", Points{0.06, -0.10, 0.022, -0.115, -0.20, -0.10, -0.222, -0.026, -0.20, 0.10, -0.154, 0.163, 0.06, 0.10, 0.091, 0.074}},
      {"Turn.other.points", Points{0.06, 0.10, -0.20, 0.10, -0.20, -0.10, 0.06, -0.10}}};
  for (const auto& [name, from, to, low, high] : {std::tuple{"left", -0.02, 0.02, 0.01, 2.0}, std::tuple{"right", -0.02, 0.02, -2.0, -0.01}, std::tuple{"other", -0.5, 0.5, -2.0, 2.0}}) {
    const std::string at = std::string("Turn.") + name;
    p[at + ".linear_min"] = from, p[at + ".linear_max"] = to, p[at + ".theta_min"] = low, p[at + ".theta_max"] = high;
  }
  return p;
}

SRF_TEST(nav_collision_monitor_velocity_polygon_sees_the_rear_corner_of_a_turn) {
  // a wall beside the rear right corner, nothing in front
  constexpr double kX = -0.15, kY = -0.14;
  {
    auto plain = turning_monitor();
    plain["polygons"] = std::vector<std::string>{"PolygonStop"};
    MonitorRig rig(plain);
    CHECK(rig.gives(kX, kY, {0, 0, 1}, {0, 0, 1}));  // the front zone alone lets the corner swing into it
  }
  MonitorRig rig(turning_monitor());
  CHECK(rig.gives(kX, kY, {0, 0, 1}, {0, 0, 0}));  // turning left swings the corner to the right
  CHECK_EQ(std::string("enabled | Turn: stop"), rig.said());
  CHECK(rig.gives(kX, kY, {0, 0, -1}, {0, 0, -1}));  // not trapped: the other turn, forward and back
  CHECK(rig.gives(kX, kY, {0.2, 0, 0.5}, {0.2, 0, 0.5}));
  CHECK(rig.gives(kX, kY, {-0.2, 0, 0}, {-0.2, 0, 0}));
  CHECK(rig.gives(kX, -kY, {0, 0, 1}, {0, 0, 1}));  // mirrored
  CHECK(rig.gives(kX, -kY, {0, 0, -1}, {0, 0, 0}));
  CHECK(rig.gives(kX, kY, {0, 0, 3}, {0, 0, 0}));  // no sub-polygon covers it: stop, as Nav2
  CHECK_EQ(std::string("enabled | Turn: velocity not covered: stop"), rig.said());
}

SRF_TEST(nav_collision_monitor_velocity_polygon_takes_no_escape) {
  auto parameters = turning_monitor();
  parameters["rotation_clearance"] = 0.1;  // smaller than the reach of the corner
  MonitorRig rig(parameters);
  CHECK(rig.gives(-0.15, -0.14, {0, 0, 1}, {0, 0, 0}));  // the point is farther than that, and still in the way
  CHECK(rig.gives(0.11, 0.0, {0, 0, 1}, {0, 0, 0.5}));   // the front zone keeps its escape
  CHECK(rig.gives(0.11, 0.0, {0.2, 0, 0}, {0, 0, 0}));
}

SRF_TEST(nav_collision_monitor_velocity_polygon_holonomic_looks_where_it_goes) {
  using Points = std::vector<double>;
  std::map<std::string, srf_engine::ParamValue> p{
      {"polygons", std::vector<std::string>{"Go"}}, {"Go.type", std::string("velocity_polygon")}, {"Go.min_points", std::int64_t{1}}, {"Go.holonomic", true},
      {"Go.velocity_polygons", std::vector<std::string>{"left", "back", "rest"}},
      {"Go.left.points", Points{0.1, 0.0, 0.1, 0.4, -0.1, 0.4, -0.1, 0.0}}, {"Go.left.direction_start_angle", 0.8}, {"Go.left.direction_end_angle", 2.3},
      {"Go.back.points", Points{0.0, 0.1, -0.4, 0.1, -0.4, -0.1, 0.0, -0.1}}, {"Go.back.direction_start_angle", 2.4}, {"Go.back.direction_end_angle", -2.4},  // across pi
      {"Go.rest.points", Points{0.01, 0.0, 0.0, 0.01, -0.01, 0.0}}};
  for (const char* name : {"left", "back", "rest"}) {
    const std::string at = std::string("Go.") + name;
    p[at + ".linear_min"] = 0.0, p[at + ".linear_max"] = 1.0, p[at + ".theta_min"] = -1.0, p[at + ".theta_max"] = 1.0;
  }
  MonitorRig rig(p);
  CHECK(rig.gives(0.0, 0.3, {0, 0.2, 0}, {0, 0, 0}));
  CHECK(rig.gives(0.0, 0.3, {0, -0.2, 0}, {0, -0.2, 0}));
  CHECK(rig.gives(-0.3, 0.0, {-0.2, 0.05, 0}, {0, 0, 0}));
  CHECK(rig.gives(-0.3, 0.0, {-0.2, -0.05, 0}, {0, 0, 0}));
  CHECK(rig.gives(-0.3, 0.0, {0, 0.2, 0}, {0, 0.2, 0}));
}

SRF_TEST(nav_collision_monitor_velocity_polygon_parameters) {
  for (const char* missing : {"Turn.velocity_polygons", "Turn.left.points", "Turn.left.linear_min", "Turn.right.theta_max"}) {
    auto parameters = turning_monitor();
    parameters.erase(missing);
    srf_engine::Context context;
    CHECK_THROWS_AS(srf_nav::CollisionMonitorNode(context, "collision_monitor", parameters), std::invalid_argument);
  }
  MonitorRig rig(turning_monitor());
  CHECK(rig.gives(-0.15, -0.14, {0, 0, 1}, {0, 0, 0}));
  rig.monitor.set_parameter("Turn.left.points", std::vector<double>{0.06, 0.1, -0.2, 0.1, -0.2, -0.1, 0.06, -0.1});
  CHECK(rig.gives(-0.15, -0.14, {0, 0, 1}, {0, 0, 1}));  // live
  CHECK_THROWS_AS(rig.monitor.set_parameter("Turn.type", std::string("circle")), srf_engine::ParameterRejectedError);  // the kind is not
  CHECK_THROWS_AS(rig.monitor.set_parameter("PolygonStop.type", std::string("velocity_polygon")), srf_engine::ParameterRejectedError);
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

// nav2 failure_tolerance: 잠깐 막히면 서서 (속도 0) 기다렸다 다시 가고, 오래 막히면 PATIENCE_EXCEEDED. 기본 0 은 바로 실패
SRF_TEST(nav_controller_server_failure_tolerance_waits_with_zero_velocity) {
  static std::atomic<bool> blocked;
  struct Gate final : srf_nav::NavControllerPlugin {
    srf_nav::Velocity compute_velocity_commands(const srf_nav::Pose2&, const srf_nav::Velocity&, const std::vector<srf_nav::Pose2>&, const srf_nav::Costmap&, double) override {
      if (blocked) throw srf_nav::ControllerError(srf_nav::FollowPathResult::NO_VALID_CONTROL, "blocked");
      return {0.2, 0.0};
    }
    std::string type() const override { return "Gate"; }
  };
  srf_nav::ControllerRegistry registry = srf_nav::builtin_controllers();
  registry.add("Gate", [] { return std::make_unique<Gate>(); });
  srf_engine::Context context;
  srf_engine::Node client(context, "client");
  srf_tf::TransformBroadcaster tf(client);
  srf_engine::msgs::TransformStamped t;
  t.header.frame_id = "odom", t.child_frame_id = "base_footprint";
  t.transform.rotation.w = 1.0;
  srf_nav::CostmapNode local(context, "local_costmap", {{"global_frame", std::string("odom")}, {"plugins", std::vector<std::string>{"inflation_layer"}}, {"rolling_window", true}});
  srf_nav::ControllerServerNode controller(context, local, "controller_server", {{"FollowPath.plugin", std::string("Gate")}}, registry);
  std::atomic<double> vx{-1.0};
  client.subscribe<srf_engine::msgs::Twist>("cmd_vel", [&](const srf_engine::msgs::Twist& m) { vx = m.linear.x; }, srf_engine::QOS_COMMAND);
  tf.send_transform(t);  // 듣는 costmap 이 생긴 뒤에
  CHECK(eventually([&] { return local.costmap() != nullptr; }));
  srf_nav::FollowPathGoal goal;
  goal.path.header.frame_id = "odom";
  for (int i = 0; i <= 20; ++i) {
    srf_engine::msgs::PoseStamped pose;
    pose.header = goal.path.header;
    pose.pose.position.x = 0.1 * i, pose.pose.orientation.w = 1.0;
    goal.path.poses.push_back(pose);
  }
  blocked = true;
  CHECK_EQ(srf_nav::FollowPathResult::NO_VALID_CONTROL, controller.follow_path(goal).error_code);  // 기본 0
  CHECK(set(client, controller.name(), {double_param("failure_tolerance", 1.0)}).results.at(0).successful);
  CHECK(!set(client, controller.name(), {double_param("failure_tolerance", -0.5)}).results.at(0).successful);
  blocked = false;
  srf_nav::FollowPathResult result;
  std::atomic<bool> done{false};
  std::thread follower([&] { result = controller.follow_path(goal), done = true; });
  CHECK(eventually([&] { return vx > 0.1; }));
  blocked = true;
  CHECK(eventually([&] { return vx == 0.0; }));
  CHECK(!done);
  blocked = false;
  CHECK(eventually([&] { return vx > 0.1; }));  // 풀리면 같은 목표를 이어 간다
  blocked = true;
  const auto start = std::chrono::steady_clock::now();
  follower.join();
  CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > 0.8);
  CHECK_EQ(srf_nav::FollowPathResult::PATIENCE_EXCEEDED, result.error_code);
  CHECK(eventually([&] { return vx == 0.0; }));
}

// <노드>/list_plugins: loaded = *_plugins 의 id 와 그 type · 설명, available = registry 의 모든 이름, current = 지금 쓰는 id. set_plugin 이 실행 중에 바꾼다 (안 불러온 type 이면 불러와서), 없는 이름은 거절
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
  const auto set = [&](const std::string& node, const std::string& plugin) {
    return srf_engine::Json::parse(client.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(node + "/set_plugin", {plugin}).data).value_or(srf_engine::Json::object());
  };
  CHECK_EQ(std::string("GridBased"), list("planner_server")["current"].as_string());
  CHECK(set("planner_server", "Theta")["ok"].as_bool());
  CHECK_EQ(std::string("Theta"), list("planner_server")["current"].as_string());
  CHECK(set("controller_server", "nav2_mppi_controller::MPPIController")["ok"].as_bool());
  CHECK_EQ(std::string("MPPIController"), list("controller_server")["current"].as_string());
  CHECK_EQ(std::size_t{2}, list("controller_server")["loaded"].as_array().size());
  CHECK(set("controller_server", "FollowPath")["ok"].as_bool());
  const auto refused = set("controller_server", "Nope");
  CHECK(!refused["ok"].as_bool() && !refused["error"].as_string().empty());
  CHECK_EQ(std::string("FollowPath"), list("controller_server")["current"].as_string());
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
