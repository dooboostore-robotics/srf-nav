// SLAM 화면 시험: 켜고 끄기가 정말 서비스로 나가는지, 충돌 감시 · 적용된 구성이 보이는지
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "core/slam_config.hpp"  // srf-map
#include "tui/slam_plugin.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

namespace {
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

SRF_TEST(slam_page_turns_slam_on_and_leaves_maps_to_the_map_panel) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  std::mutex mutex;
  std::string mode;
  auto service = robot.create_service<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", [&](const msgs::String& r) {
    std::lock_guard<std::mutex> lock(mutex);
    mode = r.data;
    return msgs::Bool{true};
  });
  const auto now = [&] { std::lock_guard<std::mutex> lock(mutex); return mode; };

  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::SlamTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 160, 36);
  robot.publish("map_list", msgs::String{R"([{"name":"office","origin":"","id":""}])"}, srf_engine::QOS_LATCHED);
  robot.publish("collision_status", msgs::String{"enabled | stop: front"}, srf_engine::QOS_LATCHED);

  drive.press("s");  // 탭 글자 = 바로 그 탭
  CHECK(drive.shows("Main › SLAM"));
  CHECK(until(drive, [&] { return drive.shows("Collision monitor") && drive.shows("enabled | stop: front"); }));
  for (const char* elsewhere : {"office", "Load", "Save the current map", "Unload the map", "Fill 3D on save"}) CHECK(!drive.shows(elsewhere));

  drive.press("t");  // 항목 키 = 바로 실행: SLAM 켜기 → set_slam_mode "mapping"
  CHECK(until(drive, [&] { return now() == "mapping" && drive.shows("SLAM is on"); }));
  robot.publish("slam_status", msgs::String{"mapping"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { drive.press("t"); return now() == "idle" && drive.shows("SLAM is off"); }));
}

// 적용된 구성이 SLAM 화면에 (읽는 규칙은 srf-map 의 시험이 본다)
SRF_TEST(slam_page_shows_the_setup_of_the_running_app) {
  srf_engine::Context::Options robot_options, viz_options;
  robot_options.network.security = false, robot_options.network.name = "robot", robot_options.network.host = "127.0.0.1", robot_options.network.port = 0;
  srf_engine::Context robot(robot_options);
  viz_options.network.security = false, viz_options.network.name = "viz", viz_options.network.add_server("127.0.0.1", robot.peer_network()->port());
  srf_engine::Context viz(viz_options);
  srf_engine::Node slam(robot, "my_slam");
  slam.publish("slam_status", msgs::String{"idle"}, srf_engine::QOS_LATCHED);
  auto plugins = slam.create_service<msgs::String, msgs::String>("my_slam/list_plugins", [](const msgs::String&) {
    return msgs::String{R"({"loop":{"current":"a::Closer","available":[{"name":"a::Closer","description":"d"}]}})"};
  });
  srf_viz::tui::App app(viz, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::SlamTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 140, 50);
  drive.press("s");
  CHECK(until(drive, [&] { return drive.shows("my_slam") && drive.shows("Closer"); }));
}
