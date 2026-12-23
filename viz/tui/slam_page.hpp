#pragma once
// SLAM · 지도 탭 (Menu): 오른쪽 = SLAM 켜고 끄기 · 저장 · 내려놓기 · 지도마다 한 줄 + 상태 (SLAM · keyframe · loop · 불러온 지도).
// 적용된 구성 (도는 노드 · 플러그인 · 받는 값 · 내는 값) 과 저장할 때의 채우기도 여기서 본다.
// 지도 줄을 고르면 불러오기 / 지우기 를 묻는다 (지우기는 한 번 더 확인). 목록이 바뀌면 메뉴를 다시 만든다.
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "core/nav_text.hpp"
#include "core/slam_config.hpp"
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
  void read_config(bool fresh);  // 적용된 구성 (core/slam_config.hpp)
  void set_fill(const std::string& name, const std::string& value);
  void done(const std::string& label, srf_viz::core::Task<srf_viz::core::Unit> task, std::string ok_text);

  srf_viz::tui::App& app_;
  MapCatalogModel& model_;
  const srf_viz::core::DeviceStatus& loop_;
  std::shared_ptr<SlamConfigReader> reader_;
  SlamConfig config_;
  std::string robot_;  // 구성을 읽은 앱 "이름#id"
  int turn_ = 0;       // 늦게 온 답이 새 값을 덮지 않게
  std::chrono::steady_clock::time_point next_{};
  std::vector<MapEntry> shown_maps_;
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_nav::viz
