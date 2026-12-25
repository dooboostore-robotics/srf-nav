#include "tui/slam_plugin.hpp"

#include "core/map_catalog_model.hpp"
#include "tui/slam_page.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"

namespace srf_nav::viz {

SlamTuiPlugin::SlamTuiPlugin() = default;
SlamTuiPlugin::~SlamTuiPlugin() = default;

void SlamTuiPlugin::install(srf_viz::tui::App& app) {
  model_ = std::make_unique<MapCatalogModel>(app.bus(), app.store());
  MapCatalogModel& model = *model_;
  loop_ = std::make_unique<srf_viz::core::DeviceStatus>(app.store(), "cartographer_node: loop");
  const srf_viz::core::DeviceStatus& loop = *loop_;
  app.navigator().route("slam", [&app, &model, &loop](const srf_viz::core::Params&) { return std::make_unique<SlamPage>(app, model, loop); });
  app.window().main_menu().add<srf_viz::tui::GoMenu>("s", srf_viz::tr("SLAM · maps"), app.window(), [&app] { return app.navigator().make("slam"); });
}

}  // namespace srf_nav::viz
