#pragma once
// SLAM · 지도 탭 (Menu): 오른쪽 = SLAM 켜고 끄기 · 저장 · 내려놓기 · 지도마다 한 줄 + 상태 (SLAM · keyframe · loop · 불러온 지도).
// 지도 줄을 고르면 불러오기 / 지우기 를 묻는다 (지우기는 한 번 더 확인). 목록이 바뀌면 메뉴를 다시 만든다.
#include <string>
#include <vector>

#include "core/nav_text.hpp"
#include "srf_viz/core/lifetime.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/tui/menus/menu.hpp"

namespace srf_viz::core {
class DeviceStatus;
}
namespace srf_viz::tui {
class App;
}

namespace srf_nav::viz {

class MapCatalogModel;

class SlamPage final : public srf_viz::tui::Menu {
 public:
  SlamPage(srf_viz::tui::App& app, MapCatalogModel& model, const srf_viz::core::DeviceStatus& loop);
  [[nodiscard]] srf_viz::tui::Lines center_lines() override;
  void tick() override;

 private:
  void rebuild();
  void open_map(const std::string& name);
  void save();
  void done(const std::string& label, srf_viz::core::Task<srf_viz::core::Unit> task, std::string ok_text);

  srf_viz::tui::App& app_;
  MapCatalogModel& model_;
  const srf_viz::core::DeviceStatus& loop_;
  std::vector<MapEntry> shown_maps_;
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_nav::viz
