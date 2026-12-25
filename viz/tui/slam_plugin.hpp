#pragma once
// srf-nav SLAM · 지도 목록 기능 (터미널): 경로 "slam" 으로 SlamPage, 메인 메뉴 한 줄.
#include <memory>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace srf_viz::core {
class DeviceStatus;
}

namespace srf_nav::viz {

class MapCatalogModel;

class SlamTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  SlamTuiPlugin();
  ~SlamTuiPlugin() override;
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"slam", srf_viz::tr("SLAM · maps")}; }
  void install(srf_viz::tui::App& app) override;

 private:
  std::unique_ptr<MapCatalogModel> model_;
  std::unique_ptr<srf_viz::core::DeviceStatus> loop_;  // cartographer 의 진단 (keyframe · loop)
};

}  // namespace srf_nav::viz
