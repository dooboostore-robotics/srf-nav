#include <algorithm>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/nodes/frontier_explorer_node.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

namespace {

// 10 x 10 m, 0.1 m 칸. 왼쪽 known 칸 수만큼 빈 칸, 나머지 모름 (-1). 가장자리는 벽.
srf_engine::msgs::OccupancyGrid room(int known_columns) {
  srf_engine::msgs::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = 0.1;
  grid.info.width = 100;
  grid.info.height = 100;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(10000, -1);
  for (int y = 0; y < 100; ++y)
    for (int x = 0; x < known_columns && x < 100; ++x)
      grid.data[static_cast<std::size_t>(y) * 100 + x] = (x == 0 || y == 0 || y == 99 || x == 99) ? 100 : 0;
  return grid;
}

}  // namespace

SRF_TEST(explore_finds_frontier_between_known_and_unknown) {
  const auto frontiers = srf_nav::find_frontiers(room(30), 1.0, 5.0);
  CHECK_EQ(std::size_t{1}, frontiers.size());
  CHECK_NEAR(2.95, frontiers[0].x, 0.11);  // 30번째 열 = 2.9~3.0 m
  CHECK_NEAR(5.0, frontiers[0].y, 0.6);
  CHECK(frontiers[0].size > 80);
  CHECK(srf_nav::find_frontiers(room(100), 1.0, 5.0).empty());  // 다 아는 방
  CHECK(srf_nav::find_frontiers(room(30), 1.0, 5.0, 1000).empty());  // 너무 작게 걸러짐
}

static void run_explore_drives_to_frontiers_until_complete(std::vector<srf_engine::Remapping> remappings = {}) {
  srf_engine::Context::Options options;
  options.remappings = std::move(remappings);
  srf_engine::Context context(options);
  srf_engine::Node world(context, "world");
  // 로봇 위치 TF (map → base_footprint)
  srf_engine::msgs::TFMessage tf;
  srf_engine::msgs::TransformStamped t;
  t.header = srf_engine::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {1.0, 5.0, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  world.publish("tf_static", tf, srf_engine::QOS_LATCHED);
  world.publish("map", room(30), srf_engine::QOS_LATCHED);
  // bt_navigator 대역: 목표에 가면 그 근처가 보인 것으로 지도를 넓힌다
  std::mutex mutex;
  std::vector<double> goals_x;
  int known = 30;
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                    srf_nav::NavigateToPoseResult>
      nav(world, srf_nav::NAVIGATE_TO_POSE_ACTION, [&](auto& handle) {
        std::lock_guard<std::mutex> lock(mutex);
        goals_x.push_back(handle.goal().pose.pose.position.x);
        known = std::min(100, known + 35);
        world.publish("map", room(known), srf_engine::QOS_LATCHED);
        return srf_nav::NavigateToPoseResult{};
      });
  srf_nav::FrontierExplorerNode explorer(context, "explore", {{"replan_period", 0.2}});
  srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> client(world, "explore");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto handle = client.send_goal(srf_engine::msgs::String{R"({"max_seconds":20})"});
  const auto outcome = handle->result(20.0);
  CHECK((outcome.status == srf_engine::GoalStatus::Succeeded));
  const auto* data = std::any_cast<srf_engine::msgs::String>(&outcome.result);
  const auto result = srf_engine::Json::parse(data ? data->data : "").value_or(srf_engine::Json());
  CHECK_EQ(std::string("complete"), result["reason"].as_string());
  std::lock_guard<std::mutex> lock(mutex);
  CHECK(goals_x.size() >= 2);  // 30 → 65 → 100 열
  CHECK(goals_x.front() < goals_x.back());  // 점점 오른쪽(모르는 쪽)으로
}

// bt_navigator 는 못 간 것도 Succeeded + error_code 로 답한다: 도착이 아니라 실패로 센다
SRF_TEST(explore_counts_a_goal_with_an_error_code_as_failed) {
  srf_engine::Context context;
  srf_engine::Node world(context, "world");
  srf_engine::msgs::TransformStamped t;
  t.header = srf_engine::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {1.0, 5.0, 0.0};
  t.transform.rotation.w = 1.0;
  srf_engine::msgs::TFMessage tf;
  tf.transforms.push_back(t);
  world.publish("tf_static", tf, srf_engine::QOS_LATCHED);
  world.publish("map", room(30), srf_engine::QOS_LATCHED);
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> nav(world, srf_nav::NAVIGATE_TO_POSE_ACTION, [](auto&) {
    srf_nav::NavigateToPoseResult result;
    result.error_code = srf_nav::ComputePathToPoseResult::NO_VALID_PATH;
    return result;
  });
  srf_nav::FrontierExplorerNode explorer(context, "explore", {{"replan_period", 0.2}});
  srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> client(world, "explore");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto outcome = client.send_goal(srf_engine::msgs::String{R"({"max_seconds":20})"})->result(20.0);
  const auto* data = std::any_cast<srf_engine::msgs::String>(&outcome.result);
  const auto result = srf_engine::Json::parse(data ? data->data : "").value_or(srf_engine::Json());
  CHECK(result["goals"].as_int() >= 1);
  CHECK_EQ(result["goals"].as_int(), result["failed"].as_int());
}

// 정지 단추가 (또는 사람의 새 목표가) 가던 목표를 거두면 다음 곳으로 가지 않고 끝낸다. 상태는 explore_status 로
SRF_TEST(explore_ends_when_somebody_else_cancels_or_replaces_its_goal) {
  for (const bool replaced : {false, true}) {
    srf_engine::Context context;
    srf_engine::Node world(context, "world");
    srf_engine::msgs::TransformStamped t;
    t.header = srf_engine::msgs::Header{0.0, "map"};
    t.child_frame_id = "base_footprint";
    t.transform.translation = {1.0, 5.0, 0.0};
    t.transform.rotation.w = 1.0;
    srf_engine::msgs::TFMessage tf;
    tf.transforms.push_back(t);
    world.publish("tf_static", tf, srf_engine::QOS_LATCHED);
    world.publish("map", room(30), srf_engine::QOS_LATCHED);
    std::atomic<int> goals{0};
    srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> nav(world, srf_nav::NAVIGATE_TO_POSE_ACTION, [&](auto& handle) {
      ++goals;
      for (int i = 0; i < 300 && !replaced && !handle.is_cancel_requested(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
      srf_nav::NavigateToPoseResult result;
      result.error_msg = replaced ? "replaced" : "canceled";  // bt_navigator 처럼: error_code 는 NONE
      return result;
    });
    std::mutex mutex;
    std::vector<std::string> told;
    const auto status = world.subscribe<srf_engine::msgs::String>("explore_status", [&](const srf_engine::msgs::String& now) { std::lock_guard<std::mutex> lock(mutex); told.push_back(now.data); }, srf_engine::QOS_LATCHED);
    srf_nav::FrontierExplorerNode explorer(context, "explore");
    srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> client(world, "explore");
    srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> stop(world, srf_nav::NAVIGATE_TO_POSE_ACTION);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto handle = client.send_goal(srf_engine::msgs::String{"{}"});
    for (int i = 0; i < 200 && goals == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!replaced) CHECK(stop.cancel_all_goals());
    const auto outcome = handle->result(2.0);
    CHECK(outcome.status != srf_engine::GoalStatus::Accepted);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_EQ(1, goals.load());
    std::lock_guard<std::mutex> lock(mutex);
    CHECK_EQ(std::string("idle"), told.front());
    CHECK(std::find(told.begin(), told.end(), "exploring frontiers=1") != told.end());
    CHECK_EQ(std::string("cancelled"), told.back());
  }
}

SRF_TEST(explore_drives_to_frontiers_until_complete) { run_explore_drives_to_frontiers_until_complete(); }
// 노드의 액션 이름을 바꿔도 서버 · 클라이언트가 같이 바뀌어 그대로 돈다 (Context::Options::remappings)
SRF_TEST(explore_drives_to_frontiers_until_complete_remapped) {
  run_explore_drives_to_frontiers_until_complete({{srf_nav::NAVIGATE_TO_POSE_ACTION, "robot1/navigate"}, {"explore", "robot1/explore"}});
}
