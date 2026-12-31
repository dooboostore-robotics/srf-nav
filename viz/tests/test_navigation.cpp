// 주행 기능 시험: 모델 규칙 (SLAM idle · 위치 모름) · 액션이 정말 나가는지 · 터미널 화면 시나리오
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

#include "core/navigation_model.hpp"
#include "tui/navigation_plugin.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_viz/core/map/layers/grid_layer.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/action_item.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

namespace {

// 가짜 nav2: navigate_to_pose 는 받은 목표를 세고, compute_path_to_pose 는 목표까지 두 점짜리 경로를 돌려준다
class FakeNav {
 public:
  explicit FakeNav(srf_engine::Context& context)
      : drive_(context, srf_nav::NAVIGATE_TO_POSE_ACTION,
               [this](auto& handle) {
                 last_x = handle.goal().pose.pose.position.x;
                 ++goals;
                 driving = true;
                 while (!handle.is_cancel_requested() && !stop) std::this_thread::sleep_for(5ms);
                 driving = false;
                 return srf_nav::NavigateToPoseResult{};
               },
               [this](const auto&) {
                 ++asked;
                 while (hold && !stop) std::this_thread::sleep_for(5ms);  // 받겠다는 답이 늦다
                 return true;
               }),
        plan_(context, srf_nav::COMPUTE_PATH_TO_POSE_ACTION, [](auto& handle) {
          srf_nav::ComputePathToPoseResult r;
          r.path.header.frame_id = "map";
          r.path.poses.resize(2);
          r.path.poses[1] = handle.goal().goal;
          return r;
        }) {}
  ~FakeNav() { stop = true; }

  std::atomic<int> goals{0}, asked{0};
  std::atomic<double> last_x{0.0};
  std::atomic<bool> stop{false}, driving{false}, hold{false};

 private:
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive_;
  srf_engine::ActionServer<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback, srf_nav::ComputePathToPoseResult> plan_;
};

template <class Pred>
bool until(srf_viz::tui::TuiDriver& drive, Pred pred) {
  for (int i = 0; i < 300; ++i) {
    drive.draw();
    if (pred()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

}  // namespace

// 대상이 둘 이상일 때 [취소 / 정지]: 어느 로봇에 보냈든 · 누가 보냈든 대상 모두 선다 (srf-nav 이슈 #4)
SRF_TEST(navigation_cancel_stops_every_target_robot) {
  const auto options = [](const std::string& name, const std::vector<std::uint16_t>& servers = {}) {
    srf_engine::Context::Options o;
    o.network.security = false;
    o.network.name = name;
    o.network.host = "127.0.0.1";
    o.network.port = 0;
    o.network.announce = false;
    for (const auto port : servers) o.network.add_server("127.0.0.1", port);
    return o;
  };
  srf_engine::Context w1(options("waffle1")), w2(options("waffle2"));
  FakeNav nav1(w1), nav2(w2);
  srf_engine::Node n1(w1, "slam", {{"node_diagnostics_period", 0.0}}), n2(w2, "slam", {{"node_diagnostics_period", 0.0}});
  for (auto* node : {&n1, &n2}) node->publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  srf_engine::Context viz(options("viz", {w1.peer_network()->port(), w2.peer_network()->port()}));
  srf_viz::tui::App app(viz, {.title = "t"});
  srf_nav::viz::NavigationModel model(app.topics(), app.actions());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> panel(viz, srf_nav::NAVIGATE_TO_POSE_ACTION);
  const auto to = [](const char* name) { return srf_engine::net::app_named(name); };
  const auto wait = [&](auto pred) { return until(drive, pred); };
  srf_viz::core::Lifetime lifetime;
  const auto answer = [&](const srf_viz::core::Task<srf_viz::core::Unit>& task) {  // "" = 됐다
    std::optional<std::string> said;
    task.then(lifetime.guard(), [&](const srf_viz::core::Result<srf_viz::core::Unit>& r) { said = r ? std::string() : r.error(); });
    CHECK(wait([&] { return said.has_value(); }));
    return said.value_or("no answer");
  };
  CHECK(wait([&] { return app.robots().names().size() == 2; }));
  app.robots().set_focus("waffle2");
  CHECK(wait([&] { return model.localized(); }));
  msgs::PoseStamped goal;
  goal.pose.position.x = 1.0;
  CHECK_EQ(std::string(), answer(model.go({1.0, 0.0, 0.0})));
  app.robots().set_focus("waffle1");
  app.robots().set_targeted("waffle2", true);
  CHECK(wait([&] { return model.localized(); }));
  CHECK_EQ(std::string(), answer(model.go({1.0, 0.0, 0.0})));
  CHECK(wait([&] { return nav1.driving && nav2.driving; }));
  CHECK_EQ(std::string(), answer(model.cancel()));
  CHECK(wait([&] { return !nav1.driving && !nav2.driving; }));  // 전에는 waffle2 가 안 섰다

  const auto other = panel.send_goal(srf_nav::NavigateToPoseGoal{goal, ""}, {}, to("waffle2"));  // 다른 패널이 보낸 목표
  CHECK(wait([&] { return nav2.driving.load(); }));
  CHECK_EQ(std::string(), answer(model.cancel()));
  CHECK(other->result(5.0).status == srf_engine::GoalStatus::Canceled);
  CHECK_EQ(std::string(srf_viz::tr("srf-nav.navigation_model.the_target_robots_have_no")), answer(model.cancel()));  // 가던 것이 없다
}

SRF_TEST(navigation_screen_guards_and_sends_initialpose_goal_preview) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  FakeNav nav(context);
  std::atomic<int> initialposes{0};
  auto sub = robot.subscribe<msgs::PoseWithCovarianceStamped>("initialpose", [&](const msgs::PoseWithCovarianceStamped&) { ++initialposes; });

  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  CHECK(drive.draw().find("SLAM idle") != std::string::npos);

  drive.open_tab("n");  // 가운데 지도에 포커스
  CHECK(drive.shows("Main › Navigation"));
  drive.press("esc").press("i");  // 오른쪽으로 → 항목 키 = 바로 실행 (Enter 없이) → 초기 위치: 지도로
  CHECK(app.window().focus() == srf_viz::tui::Window::Focus::Main);
  drive.press("enter");  // SLAM idle → 안 보낸다
  CHECK(drive.shows("SLAM is off"));
  CHECK_EQ(0, initialposes.load());

  robot.publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return drive.shows("SLAM localization"); }));
  drive.press("esc").press("i").press("enter");
  CHECK(until(drive, [&] { return initialposes.load() == 1; }));

  drive.press("esc").press("v").press("enter");  // 경로만: 미리 본 경로 겹침에 들어간다
  CHECK(until(drive, [&] { return drive.shows("The path is drawn"); }));
  auto* preview = app.map().layer("preview_path");
  CHECK(preview != nullptr);
  CHECK_EQ(0, nav.goals.load());

  drive.press("esc").press("g").press("enter");  // 목표 → navigate_to_pose (g = 이 화면의 목표, 전역 지도 탭 아님)
  CHECK(until(drive, [&] { return nav.goals.load() == 1; }));
  CHECK(until(drive, [&] { return drive.shows("On the way to"); }));
  drive.press("esc").press("x");
  CHECK(until(drive, [&] { return drive.shows("Stopped"); }));
}

// 로봇이 받겠다는 답을 아직 안 했어도 x 가 눌린다. 그 목표는 받아들여져도 남지 않는다
SRF_TEST(navigation_stop_works_while_the_goal_is_not_answered) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  FakeNav nav(context);
  nav.hold = true;
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  robot.publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return drive.shows("SLAM localization"); }));
  drive.open_tab("n").press("g").press("enter");
  CHECK(until(drive, [&] { return nav.asked.load() == 1; }));
  drive.press("esc").press("g").press("enter");  // 앞의 답을 기다리는 동안 둘째 목표는 안 나간다
  CHECK(until(drive, [&] { return drive.shows("has not answered the last request"); }));
  drive.press("esc").press("x");
  nav.hold = false;
  const auto end = std::chrono::steady_clock::now() + 300ms;
  CHECK(until(drive, [&] { return std::chrono::steady_clock::now() > end; }));
  CHECK(!nav.driving && nav.asked.load() == 1);
}

SRF_TEST(navigation_g_is_the_goal_not_the_map_tab_and_refuses_goals_off_the_map) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  FakeNav nav(context);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  app.window().main_menu().add<srf_viz::tui::ActionItem>("g", "지도 (전역 탭)", [&app] { app.ui().toast("전역 지도 탭"); });
  app.map().add_layer<srf_viz::core::GridLayer>("map", "지도", app.topics().subscribe<msgs::OccupancyGrid>("map", srf_engine::QOS_LATCHED));
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  msgs::OccupancyGrid grid;  // 0..2 m × 0..2 m, 다 아는 칸
  grid.header.frame_id = "map";
  grid.info.width = grid.info.height = 40;
  grid.info.resolution = 0.05;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(40 * 40, 0);
  robot.publish("map", grid, srf_engine::QOS_LATCHED);
  robot.publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return drive.shows("SLAM localization"); }));
  drive.open_tab("n").press("g");  // 열자마자 g
  CHECK(!drive.shows("전역 지도 탭") && drive.shows("Main › Navigation"));
  for (int i = 0; i < 12; ++i) drive.press("left");  // 지도 밖으로 십자선을 옮겨 찍는다
  drive.press("enter");
  CHECK(until(drive, [&] { return drive.shows("Outside the map"); }));
  std::this_thread::sleep_for(50ms);
  CHECK_EQ(0, nav.goals.load());
}

SRF_TEST(navigation_waypoints_refuse_when_empty) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  drive.open_tab("n").press("esc").press("G");
  CHECK(until(drive, [&] { return drive.shows("No waypoints"); }));
}

SRF_TEST(navigation_status_counts_waypoints_being_edited) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  drive.open_tab("n").press("esc").press("w");  // 경유점 고치기 → 지도로 (가운데 포커스면 w 는 지도 옮기기)
  drive.press("enter").press("right").press("enter");        // 아직 보내지 않은 두 점
  CHECK(drive.shows("Waypoints: 2"));                          // 상태도 지도 도구와 같은 점을 센다
  drive.press("backspace");
  CHECK(drive.shows("Waypoints: 1"));
}

SRF_TEST(navigation_state_shows_every_robot_in_all_view) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  srf_nav::viz::NavigationModel model(app.topics(), app.actions());
  auto& slam = app.topics().subscribe<msgs::String>("slam_status", srf_engine::QOS_LATCHED);
  auto& goal = app.topics().subscribe<msgs::String>("goal_status", srf_engine::QOS_LATCHED);
  slam.accept("robot1", msgs::String{"localization"});
  slam.accept("robot2", msgs::String{"localization"});
  slam.accept("d1", msgs::String{"mapping"});
  goal.accept("robot1", msgs::String{"active"});
  CHECK_EQ(std::string("SLAM, several apps: localization 2 · mapping 1"), model.slam_text());
  CHECK(!model.all_localized());
  CHECK_EQ(std::string("Goal: active"), model.goal_text());  // 목표를 낸 로봇이 하나뿐
  goal.accept("robot2", msgs::String{"failed"});
  CHECK_EQ(std::string("Goal, several apps: active 1 · failed 1"), model.goal_text());
  app.robots().set_focus("d1");  // 보는 로봇이 있으면 그 로봇 것만
  CHECK_EQ(std::string("SLAM mapping"), model.slam_text());
  CHECK_EQ(std::string("No goal"), model.goal_text());
}

// 가는 길: 경로 위의 로봇에서 끝까지 남은 길이 · 이번 길의 가장 긴 것 대비 온 만큼
SRF_TEST(navigation_trip_follows_the_plan) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_nav::viz::NavigationModel model(app.topics(), app.actions());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  const auto at = [&](double x) {
    msgs::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "base_footprint";
    tf.transform.translation.x = x;
    tf.transform.rotation.w = 1.0;
    robot.publish("tf", msgs::TFMessage{{tf}});
  };
  const auto near = [&](double remaining, double ratio) {
    const auto trip = model.trip(app.frames());
    return trip && std::abs(trip->remaining - remaining) < 0.01 && std::abs(trip->ratio - ratio) < 0.01;
  };
  CHECK(!model.trip(app.frames()));  // 목표 없음
  msgs::Path plan;  // ㄱ자: (0,0) → (2,0) → (2,2) = 4 m
  plan.header.frame_id = "map";
  for (const auto& [x, y] : {std::pair{0.0, 0.0}, std::pair{1.0, 0.0}, std::pair{2.0, 0.0}, std::pair{2.0, 1.0}, std::pair{2.0, 2.0}}) {
    msgs::PoseStamped p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    plan.poses.push_back(p);
  }
  at(0.0);
  robot.publish("plan", plan, srf_engine::QOS_LATCHED);
  robot.publish("goal_status", msgs::String{"planning"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { const auto trip = model.trip(app.frames()); return trip && std::isnan(trip->ratio); }));  // 앞 목표의 경로로 재지 않는다
  robot.publish("goal_status", msgs::String{"following"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return near(4.0, 0.0); }));
  at(1.0);
  CHECK(until(drive, [&] { return near(3.0, 0.25); }));
  CHECK(until(drive, [&] { return drive.shows("3.0 m"); }));  // 개요의 목표 줄
  CHECK(drive.shows("●▸"));
  // 가는 중에 새 목표 (planning 을 거치지 않는 navigator): 앞 길의 길이로 재지 않는다 · 갔다 돌아오는 길은 앞쪽 다리에 붙어 있다
  for (auto& p : plan.poses) p.pose.position.y = 0.0;
  for (std::size_t i = 0; i < plan.poses.size(); ++i) plan.poses[i].pose.position.x = std::vector<double>{1.0, 1.5, 2.0, 1.5, 0.5}[i];
  robot.publish("plan", plan, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return near(2.5, 0.0); }));
  at(1.5);
  CHECK(until(drive, [&] { return near(2.0, 0.2); }));
  at(2.0);
  CHECK(until(drive, [&] { return near(1.5, 0.4); }));
  at(1.5);
  CHECK(until(drive, [&] { return near(1.0, 0.6); }));
  robot.publish("goal_status", msgs::String{"reached"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return near(0.0, 1.0) && drive.shows("arrived"); }));
  robot.publish("goal_status", msgs::String{"plan failed (goal blocked?)"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return !model.trip(app.frames()); }));
}
