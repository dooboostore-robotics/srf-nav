#include "tui/navigation_page.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include "core/navigation_model.hpp"
#include "srf_viz/core/map/layers/grid_layer.hpp"
#include "srf_viz/core/map/tools/pose_tool.hpp"
#include "srf_viz/core/map/tools/waypoint_tool.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/action_item.hpp"

namespace srf_nav::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;

namespace {
std::string where(core::Pose2 p) {
  char text[64];
  std::snprintf(text, sizeof(text), "(%.2f, %.2f, %.0f°)", p.x, p.y, p.yaw * 180.0 / 3.141592653589793);
  return text;
}
}  // namespace

tui::Line goal_line(NavigationModel& model, const core::Frames& frames) {
  const std::string status = model.goal_status();
  const bool failed = status.find("fail") != std::string::npos || status.find("abort") != std::string::npos;
  tui::Line line{.text = "목표", .tone = failed ? core::Tone::Error : core::Tone::Normal, .value = status.empty() ? std::string("없음") : status};
  const auto trip = model.trip(frames);
  if (!trip) return line;
  line.figure = core::Journey{trip->ratio};
  if (trip->ratio >= 1.0) {
    line.value = "도착";
  } else if (!std::isnan(trip->remaining)) {
    char text[32];
    std::snprintf(text, sizeof(text), "%.1f m", trip->remaining);
    line.value = text;
  }
  if (status != "following" && status != "reached" && line.value != status) line.note = status;
  return line;
}

NavigationPage::NavigationPage(tui::App& app, NavigationModel& model) : Menu("주행"), app_(app), model_(model) {
  add<tui::ActionItem>("i", "초기 위치 찍기 (initialpose)", [this] { pick_initial_pose(); });
  add<tui::ActionItem>("g", "목표 찍고 가기", [this] { pick_goal(false); });
  add<tui::ActionItem>("v", "목표 찍고 경로만 보기", [this] { pick_goal(true); });
  add<tui::ActionItem>("w", "경유점 고치기", [this] { edit_waypoints(); });
  add<tui::ActionItem>("G", "경유점 따라 가기", [this] {
    sync_waypoints();
    app_.ui().run("경유점 주행", model_.go_waypoints(), lifetime_.guard(), [this](const core::Unit&) {
      app_.ui().toast("경유점 " + std::to_string(model_.waypoints().size()) + "개로 출발");
    });
  });
  add<tui::ActionItem>("V", "경유점 경로만 보기", [this] {
    sync_waypoints();
    app_.ui().run("경유점 경로", model_.preview_waypoints(), lifetime_.guard(), [this](const core::Unit&) { app_.ui().toast("경로를 그렸습니다"); });
  });
  add<tui::ActionItem>("x", "멈추기 (보낸 주행 취소)", [this] {
    app_.ui().run("멈추기", model_.cancel(), lifetime_.guard(), [this](const core::Unit&) { app_.ui().toast("멈췄습니다"); });
  });
}

void NavigationPage::on_leave() {
  sync_waypoints();
  app_.map().reset_tool();
}

void NavigationPage::sync_waypoints() {
  if (const auto* tool = dynamic_cast<const core::WaypointTool*>(&app_.map().tool())) model_.set_waypoints(tool->points());
}

tui::Lines NavigationPage::center_lines() {
  sync_waypoints();
  tui::Lines lines = {goal_line(model_, app_.frames()),  // 맨 위 — 80×24 에서는 한두 줄만 보인다
                      {.text = "SLAM", .tone = model_.localized() ? core::Tone::Good : core::Tone::Warn, .value = model_.slam_status()},
                      {"경유점 " + std::to_string(model_.waypoints().size()) + "개"}};
  for (const auto& p : model_.waypoints()) lines.push_back({"  " + where(p), core::Tone::Dim});
  lines.push_back({.text = "도구", .tone = core::Tone::Dim, .value = app_.map().tool().title()});
  return lines;
}

void NavigationPage::pick_initial_pose() {
  app_.map().set_tool(std::make_unique<core::PoseTool>("초기 위치", core::palette::kStart, [this](core::Pose2 p) {
    if (const auto refused = model_.set_initial_pose(p)) {
      app_.ui().toast(*refused, core::Tone::Warn);
    } else {
      app_.ui().toast("초기 위치 " + where(p));
    }
  }));
  app_.window().focus_map();
}

void NavigationPage::pick_goal(bool preview) {
  app_.map().set_tool(std::make_unique<core::PoseTool>(preview ? "경로 볼 목표" : "목표", core::palette::kGoal, [this, preview](core::Pose2 p) {
    if (!on_known_map(p.point())) {
      app_.ui().toast("지도 밖 · 모르는 곳 " + where(p) + " — 목표를 보내지 않았습니다", core::Tone::Warn);
      return;
    }
    if (preview) {
      app_.ui().run("경로 계산", model_.preview(p), lifetime_.guard(), [this](const core::Unit&) { app_.ui().toast("경로를 그렸습니다"); });
    } else {
      app_.ui().run("목표 보내기", model_.go(p), lifetime_.guard(), [this, p](const core::Unit&) { app_.ui().toast("목표 " + where(p) + " 로 출발"); });
    }
  }));
  app_.window().focus_map();
}

void NavigationPage::edit_waypoints() {
  app_.map().set_tool(std::make_unique<core::WaypointTool>(
      model_.waypoints(),
      [this](const std::vector<core::Pose2>& points) {
        model_.set_waypoints(points);
        app_.ui().run("경유점 주행", model_.go_waypoints(), lifetime_.guard(), [this](const core::Unit&) {
          app_.ui().toast("경유점 " + std::to_string(model_.waypoints().size()) + "개로 출발");
        });
      },
      [this](core::Point2 at) { return snapped(at); }));
  app_.window().focus_map();
}

bool NavigationPage::on_known_map(core::Point2 at) const {
  const auto* grid = dynamic_cast<const core::GridLayer*>(app_.map().layer("map"));
  return grid == nullptr || grid->grid().empty() || grid->grid().known(at);  // 지도가 없으면 막지 않는다 (주행 서버가 판단)
}

core::Point2 NavigationPage::snapped(core::Point2 at) const {
  const auto* grid = dynamic_cast<const core::GridLayer*>(app_.map().layer("map"));
  return grid != nullptr ? center_snap_.snap(grid->grid(), at).point : at;
}

}  // namespace srf_nav::viz
