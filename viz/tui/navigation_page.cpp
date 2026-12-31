#include "tui/navigation_page.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "core/navigation_model.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/map/layers/grid_layer.hpp"
#include "srf_viz/core/map/tools/pose_tool.hpp"
#include "srf_viz/core/map/tools/waypoint_tool.hpp"
#include "srf_viz/core/presentation/dialogs/busy_dialog_model.hpp"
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
  tui::Line line{.text = srf_viz::tr("srf-nav.navigation.goal"), .tone = failed ? core::Tone::Error : core::Tone::Normal, .value = status.empty() ? std::string(srf_viz::tr("srf-nav.common.none")) : status};
  const auto trip = model.trip(frames);
  if (!trip) return line;
  line.figure = core::Journey{trip->ratio};
  if (trip->ratio >= 1.0) {
    line.value = srf_viz::tr("srf-nav.navigation.arrived");
  } else if (!std::isnan(trip->remaining)) {
    char text[32];
    std::snprintf(text, sizeof(text), "%.1f m", trip->remaining);
    line.value = text;
  }
  if (status != "following" && status != "reached" && line.value != status) line.note = status;
  return line;
}

NavigationPage::NavigationPage(tui::App& app, NavigationModel& model) : Menu(srf_viz::i18n::tr_later("srf-nav.common.navigation")), app_(app), model_(model) {
  add<tui::ActionItem>("i", srf_viz::i18n::tr_later("srf-nav.navigation.set_the_position_initialpose"), [this] { pick_initial_pose(); });
  add<tui::ActionItem>("g", srf_viz::i18n::tr_later("srf-nav.navigation.set_a_goal_and_go"), [this] { pick_goal(false); });
  add<tui::ActionItem>("v", srf_viz::i18n::tr_later("srf-nav.navigation.set_a_goal_show_the"), [this] { pick_goal(true); });
  add<tui::ActionItem>("w", srf_viz::i18n::tr_later("srf-nav.navigation.edit_the_waypoints"), [this] { edit_waypoints(); });
  add<tui::ActionItem>("G", srf_viz::i18n::tr_later("srf-nav.navigation.go_through_the_waypoints"), [this] {
    sync_waypoints();
    go_waypoints();
  });
  add<tui::ActionItem>("V", srf_viz::i18n::tr_later("srf-nav.navigation.path_of_the_waypoints_only"), [this] {
    sync_waypoints();
    tell(srf_viz::tr("srf-nav.navigation.path_of_the_waypoints"), model_.preview_waypoints(), srf_viz::tr("srf-nav.navigation.the_path_is_drawn"));
  });
  add<tui::ActionItem>("x", srf_viz::i18n::tr_later("srf-nav.navigation.stop_cancel_what_was_sent"), [this] {
    tell(srf_viz::tr("srf-nav.navigation.stop"), model_.cancel(), srf_viz::tr("srf-nav.navigation.stopped"));
  });
}

// 창을 띄우지 않는다: 처리 중 창은 키를 막아 답을 기다리는 동안 멈추기 (x) 를 못 누른다. 화면을 떠나도 답은 알린다
void NavigationPage::tell(const std::string& what, const core::Task<core::Unit>& task, std::string done) {
  app_.ui().toast(what + " · " + srf_viz::tr(core::BusyDialogModel::kNote));
  task.then(model_.guard(), [&ui = app_.ui(), what, done = std::move(done)](const core::Result<core::Unit>& result) {
    if (result) ui.toast(done);
    else ui.toast(srf_viz::i18n::text("srf-viz.ui.failed", what.c_str(), result.error().c_str()), core::Tone::Error);
  });
}

void NavigationPage::go_waypoints() {
  tell(srf_viz::tr("srf-nav.navigation.through_the_waypoints"), model_.go_waypoints(), srf_viz::i18n::text("srf-nav.navigation.started_with_waypoints_2", model_.waypoints().size()));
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
                      {srf_viz::i18n::text("srf-nav.navigation.waypoints_2", model_.waypoints().size())}};
  for (const auto& p : model_.waypoints()) lines.push_back({"  " + where(p), core::Tone::Dim});
  lines.push_back({.text = srf_viz::tr("srf-nav.common.tool"), .tone = core::Tone::Dim, .value = app_.map().tool().title()});
  return lines;
}

void NavigationPage::pick_initial_pose() {
  app_.map().set_tool(std::make_unique<core::PoseTool>(srf_viz::i18n::tr_later("srf-nav.navigation.initial_position"), core::palette::kStart, [this](core::Pose2 p) {
    if (const auto refused = model_.set_initial_pose(p)) {
      app_.ui().toast(*refused, core::Tone::Warn);
    } else {
      app_.ui().toast(srf_viz::i18n::text("srf-nav.navigation.initial_position_2", where(p).c_str()));
    }
  }));
  app_.window().focus_map();
}

void NavigationPage::pick_goal(bool preview) {
  app_.map().set_tool(std::make_unique<core::PoseTool>(preview ? srf_viz::i18n::tr_later("srf-nav.navigation.goal_for_the_path") : srf_viz::i18n::tr_later("srf-nav.navigation.goal"), core::palette::kGoal, [this, preview](core::Pose2 p) {
    if (!on_known_map(p.point())) {
      app_.ui().toast(srf_viz::i18n::text("srf-nav.navigation.outside_the_map_or_unknown", where(p).c_str()), core::Tone::Warn);
      return;
    }
    if (preview) {
      tell(srf_viz::tr("srf-nav.navigation.plan_a_path"), model_.preview(p), srf_viz::tr("srf-nav.navigation.the_path_is_drawn"));
    } else {
      tell(srf_viz::tr("srf-nav.navigation.send_the_goal"), model_.go(p), srf_viz::i18n::text("srf-nav.navigation.on_the_way_to", where(p).c_str()));
    }
  }));
  app_.window().focus_map();
}

void NavigationPage::edit_waypoints() {
  app_.map().set_tool(std::make_unique<core::WaypointTool>(
      model_.waypoints(),
      [this](const std::vector<core::Pose2>& points) {
        model_.set_waypoints(points);
        go_waypoints();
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
