#pragma once
// srf-nav 주행 기능 (터미널): 지도에 costmap · 경로 겹침을 더하고, 상태바에 SLAM · 목표 칸, 메인 메뉴 · 경로 "navigation" 으로 주행 화면.
#include <memory>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace srf_nav::viz {

class NavigationModel;

class NavigationTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  NavigationTuiPlugin();
  ~NavigationTuiPlugin() override;
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"navigation", srf_viz::tr("srf-nav.navigation.navigation_goals_waypoints")}; }
  void install(srf_viz::tui::App& app) override;

 private:
  std::unique_ptr<NavigationModel> model_;
};

}  // namespace srf_nav::viz
