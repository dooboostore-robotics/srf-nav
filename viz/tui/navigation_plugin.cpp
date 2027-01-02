#include "tui/navigation_plugin.hpp"

#include "core/navigation_model.hpp"
#include "tui/navigation_page.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/map/layers/costmap_layer.hpp"
#include "srf_viz/core/map/layers/path_layer.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/bars/state/text_state.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"

namespace srf_nav::viz {

namespace core = srf_viz::core;
namespace tui = srf_viz::tui;
namespace msgs = srf_engine::msgs;

NavigationTuiPlugin::NavigationTuiPlugin() = default;
NavigationTuiPlugin::~NavigationTuiPlugin() = default;

void NavigationTuiPlugin::install(tui::App& app) {
  app.add_lang(SRF_NAV_LANG);
  model_ = std::make_unique<NavigationModel>(app.topics(), app.actions());
  NavigationModel& model = *model_;

  auto& map = app.map();
  map.add_layer<core::CostmapLayer>("global_costmap", srf_viz::i18n::tr_later("srf-nav.navigation.global_costmap"), app.topics().subscribe<msgs::OccupancyGrid>("global_costmap/costmap", srf_engine::QOS_LATCHED));
  map.add_layer<core::CostmapLayer>("local_costmap", srf_viz::i18n::tr_later("srf-nav.navigation.local_costmap"), app.topics().subscribe<msgs::OccupancyGrid>("local_costmap/costmap", srf_engine::QOS_LATCHED));
  map.add_layer<core::PathLayer>("plan", srf_viz::i18n::tr_later("srf-nav.navigation.plan"), app.topics().subscribe<msgs::Path>("plan", srf_engine::QOS_LATCHED), app.frames(), core::palette::kPlan);
  map.add_layer<core::PathLayer>("local_plan", srf_viz::i18n::tr_later("srf-nav.navigation.local_plan"), app.topics().subscribe<msgs::Path>("local_plan", srf_engine::QOS_SENSOR_DATA), app.frames(),
                                 core::palette::kLocalPlan);
  map.add_layer<core::PathLayer>("preview_path", srf_viz::i18n::tr_later("srf-nav.navigation.path_preview"), model.preview_path(), app.frames(), core::palette::kWaypoint);

  app.navigator().route("navigation", [&app, &model](const core::Params&) { return std::make_unique<NavigationPage>(app, model); });
  const auto open = [&app] { app.window().navigate("navigation"); };
  app.window().state_bar().add<tui::TextState>(
      1, [&model] { return model.slam_text(); }, [&model] { return model.all_localized() ? core::Tone::Good : core::Tone::Warn; }, open);
  app.window().state_bar().add<tui::TextState>(
      1, [&model] { return model.goal_text(); },
      [&model] { const auto s = model.goal_text(); return s.find("fail") != std::string::npos || s.find("abort") != std::string::npos ? core::Tone::Error : core::Tone::Normal; },
      open, [&app, &model]() -> tui::Lines {
        if (app.robots().focus().empty() && app.robots().names().size() > 1) return {{model.goal_text()}};
        return {goal_line(model, app.frames())};
      });
  app.window().main_menu().add<tui::GoMenu>("n", srf_viz::i18n::tr_later("srf-nav.navigation.navigation_goals_waypoints"), app.window(), [&app] { return app.navigator().make("navigation"); });
}

}  // namespace srf_nav::viz
