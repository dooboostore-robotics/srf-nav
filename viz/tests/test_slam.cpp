// SLAM · 지도 화면 시험: 목록 · SLAM 켜기 · 저장 이름 · 지우기 확인이 정말 서비스로 나가는지
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "tui/slam_plugin.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_map/map_srv.hpp"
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

SRF_TEST(slam_page_lists_maps_toggles_saves_and_confirms_delete) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  std::mutex mutex;
  std::string mode, saved, deleted, loaded;
  auto s1 = robot.create_service<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", [&](const msgs::String& r) {
    std::lock_guard<std::mutex> lock(mutex);
    mode = r.data;
    return msgs::Bool{true};
  });
  auto s2 = robot.create_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", [&](const srf_map::SaveMapRequest& r) {
    std::lock_guard<std::mutex> lock(mutex);
    saved = r.map_url;
    return srf_map::SaveMapResponse{true};
  });
  auto s3 = robot.create_service<srf_map::DeleteMapRequest, srf_map::DeleteMapResponse>("map_catalog/delete_map", [&](const srf_map::DeleteMapRequest& r) {
    std::lock_guard<std::mutex> lock(mutex);
    deleted = r.map_url;
    return srf_map::DeleteMapResponse{true, ""};
  });
  auto s4 = robot.create_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", [&](const srf_map::LoadMapRequest& r) {
    std::lock_guard<std::mutex> lock(mutex);
    loaded = r.map_url;
    srf_map::LoadMapResponse ok;
    ok.result = srf_map::LoadMapResponse::RESULT_SUCCESS;
    return ok;
  });
  const auto get = [&](std::string& s) { std::lock_guard<std::mutex> lock(mutex); return s; };

  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::SlamTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  robot.publish("map_list", msgs::String{R"([{"name":"office","origin":"","id":""},{"name":"lab","origin":"abcdef0123456789","id":"0123456789abcdef"}])"}, srf_engine::QOS_LATCHED);

  drive.press("s");  // 탭 글자 = 바로 그 탭
  CHECK(drive.shows("메인 › SLAM · 지도"));
  CHECK(until(drive, [&] { return drive.shows("2) lab · abcdef/012345"); }));
  CHECK(drive.shows("저장된 지도가 없습니다") == false);

  drive.press("t");  // 항목 키 = 바로 실행: SLAM 켜기 → set_slam_mode "mapping"
  CHECK(until(drive, [&] { return get(mode) == "mapping" && drive.shows("SLAM 을 켰습니다"); }));

  drive.press("s").type("first").press("enter");  // 저장 이름
  CHECK(until(drive, [&] { return get(saved) == "first" && drive.shows("저장했습니다: first"); }));

  drive.press("1").press("enter");
  drive.press("enter");  // office → 불러오기
  CHECK(until(drive, [&] { return get(loaded) == "office" && drive.shows("불러오는 중"); }));

  drive.press("2").press("enter").press("down").press("enter");  // lab → 지우기 → 확인 창
  CHECK(drive.shows("지울까요?"));
  drive.press("n");  // 아니오 → 안 지운다
  std::this_thread::sleep_for(50ms);
  CHECK(get(deleted).empty());
  drive.press("2").press("enter").press("down").press("enter").press("y");
  CHECK(until(drive, [&] { return get(deleted) == "lab"; }));
}
