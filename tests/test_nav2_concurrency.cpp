#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/math.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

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
  const int wall_x = static_cast<int>(1.0 / kMapResolution);
  for (int y = 0; y < kMapHeight; ++y) {
    if (y >= 18 && y < 30) {
      continue;
    }
    map.data[static_cast<std::size_t>(y) * kMapWidth + wall_x] = 100;
  }
  return map;
}

srf_engine::msgs::LaserScan make_scan(double stamp) {
  srf_engine::msgs::LaserScan scan;
  scan.header = srf_engine::msgs::Header{stamp, "base_scan"};
  scan.angle_min = 0.0;
  scan.angle_max = 2.0 * 3.14159265358979323846;
  scan.angle_increment = scan.angle_max / 360.0;
  scan.range_min = 0.05;
  scan.range_max = 12.0;
  scan.ranges.assign(360, 5.0F);
  for (int i = 0; i < 360; ++i) {
    if (i % 37 == 0) {
      scan.ranges[static_cast<std::size_t>(i)] = 0.8F;
    }
  }
  return scan;
}

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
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

// 겹쳐 불리면 센다 (플러그인은 잠금 없이 자기 상태를 쓴다: Smac2D 의 expanded_ 등)
struct OnePlanner final : srf_nav::NavPlannerPlugin {
  static inline std::atomic<int> inside{0}, calls{0}, overlapped{0};
  std::vector<std::pair<double, double>> create_plan(const srf_nav::Costmap&, const srf_nav::Pose2& start, const srf_nav::Pose2& goal) override {
    if (inside.fetch_add(1) > 0) overlapped.fetch_add(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    inside.fetch_sub(1), calls.fetch_add(1);
    return {{start.x, start.y}, {goal.x, goal.y}};
  }
  [[nodiscard]] std::string type() const override { return "OnePlanner"; }
};

}  // namespace

// compute_path_to_pose 와 compute_path_through_poses 는 서로 다른 스레드에서 돈다: 같은 플러그인에는 하나씩 들어간다 (nav2 planner_server 도 둘을 잠근다)
SRF_TEST(nav2_planner_server_calls_a_plugin_one_at_a_time) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  static_tf.send_transform(transform("map", "base_footprint", 0.5, 1.2, 0.0));
  srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer"}}, {"robot_radius", 0.1}});
  srf_nav::PlannerRegistry registry = srf_nav::builtin_planners();
  registry.add("OnePlanner", [] { return std::make_unique<OnePlanner>(); });
  srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"GridBased.plugin", std::string("OnePlanner")}}, registry);
  CHECK(wait_until([&] { return global.costmap() != nullptr && global.get_robot_pose().has_value(); }));
  srf_engine::ActionClient<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback, srf_nav::ComputePathToPoseResult> one(sim, srf_nav::COMPUTE_PATH_TO_POSE_ACTION);
  srf_engine::ActionClient<srf_nav::ComputePathThroughPosesGoal, srf_nav::ComputePathThroughPosesFeedback, srf_nav::ComputePathThroughPosesResult> through(sim, srf_nav::COMPUTE_PATH_THROUGH_POSES_ACTION);
  srf_nav::ComputePathToPoseGoal goal;
  goal.goal.header.frame_id = "map";
  goal.goal.pose.position = {0.8, 1.2, 0.0};
  srf_nav::ComputePathThroughPosesGoal goals;
  goals.goals = {goal.goal, goal.goal, goal.goal, goal.goal};
  const auto a = through.send_goal(goals);
  std::vector<decltype(one.send_goal(goal))> singles;
  for (int i = 0; i < 4; ++i) singles.push_back(one.send_goal(goal));
  CHECK(a->result(5.0).status == srf_engine::GoalStatus::Succeeded);
  for (const auto& single : singles) CHECK(single->result(5.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK_EQ(8, OnePlanner::calls.load());
  CHECK_EQ(0, OnePlanner::overlapped.load());
}

// TSan/동시성 스트레스 전용. 일반 테스트에서는 SRF_STRESS가 없으면 건너뛴다.
//   SRF_STRESS=1 TSAN_OPTIONS=halt_on_error=0 ./srf_core_tests
SRF_TEST(concurrency_nav2_stack_executor_10) {
  if (std::getenv("SRF_STRESS") == nullptr) {
    return;
  }

  srf_engine::Context::Options options;
  options.executor_threads = 10;
  srf_engine::Context context(options);

  srf_engine::Node sim(context, "stress_sim");
  srf_engine::Node monitor(context, "stress_monitor");
  sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  static_tf.send_transform(transform("map", "odom", 0.0, 0.0, 0.0));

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
       {"controller_frequency", 50.0},
       {"max_linear_accel", 0.0},
       {"max_angular_accel", 0.0}});
  srf_nav::BehaviorServerNode behavior(context);
  srf_nav::BtNavigatorNode bt(
      context, "bt_navigator",
      {{"replanning_period", 0.5}, {"number_of_recoveries", 1}});

  std::atomic<bool> stop{false};
  std::atomic<int> scans{0};
  std::atomic<int> odoms{0};
  std::atomic<int> plans{0};
  std::atomic<int> commands{0};

  monitor.subscribe<srf_engine::msgs::Path>("plan", [&](const srf_engine::msgs::Path&) { plans.fetch_add(1); });
  monitor.subscribe<srf_engine::msgs::Twist>("cmd_vel_nav",
                                       [&](const srf_engine::msgs::Twist&) { commands.fetch_add(1); });

  std::thread scan_thread([&] {
    srf_engine::Node node(context, "stress_scan");
    while (!stop.load()) {
      node.publish("scan", make_scan(node.now()), srf_engine::QOS_SENSOR_DATA);
      scans.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
  std::thread odom_thread([&] {
    srf_engine::Node node(context, "stress_odom");
    srf_tf::TransformBroadcaster broadcaster(node);
    int step = 0;
    while (!stop.load()) {
      const double x = 0.3 + 0.001 * static_cast<double>(step++ % 100);
      broadcaster.send_transform(transform("odom", "base_footprint", x, 1.2, 0.0));
      odoms.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  CHECK(wait_until([&] { return global.costmap() != nullptr; }, 3.0));
  CHECK(wait_until([&] { return scans.load() > 2 && odoms.load() > 5; }, 2.0));

  srf_engine::msgs::PoseStamped goal;
  goal.header = srf_engine::msgs::Header{sim.now(), "map"};
  goal.pose.position = {2.5, 1.2, 0.0};
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal,
                      srf_nav::NavigateToPoseFeedback,
                      srf_nav::NavigateToPoseResult>
      nav_client(context, srf_nav::NAVIGATE_TO_POSE_ACTION);
  const auto handle = nav_client.send_goal(srf_nav::NavigateToPoseGoal{goal, ""});
  CHECK(handle->accepted());
  CHECK(wait_until([&] { return plans.load() > 0; }, 3.0));
  CHECK(wait_until([&] { return commands.load() > 0; }, 3.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  CHECK(scans.load() > 10);
  CHECK(odoms.load() > 20);
  (void)handle->cancel();

  stop.store(true);
  scan_thread.join();
  odom_thread.join();
  CHECK(wait_until([&] { return global.costmap() != nullptr; }, 1.0));
  context.shutdown();
}

// 앱이 만든 플래너: 상속받아 등록하고 set_plugin 으로 고른다 — 계획하는 중에도 (srf-engine docs/plugins.md 의 예제와 같은 코드). TSan 으로도 돈다
namespace my_app {
class StraightPlanner final : public srf_nav::NavPlannerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override {
    NavPlannerPlugin::configure(node, name);
    step_ = node.declare_parameter<double>(name + ".step", 0.1, [](double value) { return value > 0.0; });
  }
  std::vector<std::pair<double, double>> create_plan(const srf_nav::Costmap& costmap, const srf_nav::Pose2& start, const srf_nav::Pose2& goal) override {
    const int count = std::max(1, static_cast<int>(std::ceil(std::hypot(goal.x - start.x, goal.y - start.y) / step_.value())));
    std::vector<std::pair<double, double>> points;
    for (int i = 0; i <= count; ++i) {
      const double t = static_cast<double>(i) / count;
      points.emplace_back(start.x + (goal.x - start.x) * t, start.y + (goal.y - start.y) * t);
      if (costmap.cost_at(points.back().first, points.back().second) >= srf_nav::LETHAL_OBSTACLE)
        throw srf_nav::PlannerError(srf_nav::ComputePathToPoseResult::NO_VALID_PATH, "something is on the straight line");
    }
    return points;
  }
  [[nodiscard]] std::string type() const override { return "my_app::StraightPlanner"; }
  [[nodiscard]] std::string description() const override { return "A straight line, or nothing"; }

 private:
  srf_engine::Parameter<double> step_;
};
}  // namespace my_app

SRF_TEST(nav2_an_app_adds_its_own_planner_and_switches_to_it) {
  srf_engine::Context context;
  srf_engine::Node sim(context, "sim");
  sim.publish("map", make_map(), srf_engine::QOS_LATCHED);
  srf_tf::StaticTransformBroadcaster static_tf(sim);
  static_tf.send_transform(transform("map", "base_footprint", 0.5, 1.2, 0.0));
  srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer"}}, {"robot_radius", 0.1}});
  srf_nav::PlannerRegistry registry = srf_nav::builtin_planners();
  registry.add("my_app::StraightPlanner", [] { return std::make_unique<my_app::StraightPlanner>(); });
  srf_nav::PlannerServerNode planner(context, global, "planner_server", {{"StraightPlanner.step", 0.04}}, registry);
  CHECK(wait_until([&] { return global.costmap() != nullptr && global.get_robot_pose().has_value(); }));
  const auto set = [&](const std::string& plugin) { return sim.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("planner_server/set_plugin", {plugin}).data; };
  srf_nav::ComputePathToPoseGoal goal;
  goal.goal.header.frame_id = "map";
  goal.goal.pose.position = {0.8, 1.2, 0.0};
  const std::string ok = R"({"ok":true})";
  CHECK_EQ(ok, set("my_app::StraightPlanner"));
  CHECK_EQ(std::size_t{9}, planner.compute_path(goal).path.poses.size());  // 0.3 m 를 0.04 m 까지로: 여덟 토막
  CHECK(planner.planner_ids() == (std::vector<std::string>{"GridBased", "StraightPlanner"}));

  std::atomic<bool> stop{false};
  std::atomic<int> wrong{0};
  std::thread person([&] {
    while (!stop)
      for (const char* wanted : {"GridBased", "StraightPlanner", "nav2_theta_star_planner::ThetaStarPlanner"}) if (set(wanted) != ok) ++wrong;
  });
  for (int i = 0; i < 200; ++i) if (planner.compute_path(goal).error_code != srf_nav::ComputePathToPoseResult::NONE) ++wrong;
  stop = true;
  person.join();
  CHECK_EQ(0, wrong.load());
}
