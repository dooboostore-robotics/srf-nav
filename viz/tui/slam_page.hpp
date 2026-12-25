#pragma once
// SLAM 탭 (Menu): 오른쪽 = SLAM 켜고 끄기, 가운데 = 상태 (SLAM · keyframe · loop · 충돌 감시) 와 적용된 구성 (도는 노드 · 플러그인 · 받는 값 · 내는 값).
// 저장된 지도와 저장할 때 채우기는 srf-map 의 MapsPage.
#include <chrono>
#include <memory>
#include <string>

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

using srf_map::viz::SlamConfig;
using srf_map::viz::SlamConfigReader;

class SlamModel;

class SlamPage final : public srf_viz::tui::Menu {
 public:
  SlamPage(srf_viz::tui::App& app, SlamModel& model, const srf_viz::core::DeviceStatus& loop);
  [[nodiscard]] srf_viz::tui::Lines center_lines() override;
  void tick() override;

 private:
  void read_config();  // 적용된 구성 (core/slam_config.hpp)
  void done(const std::string& label, srf_viz::core::Task<srf_viz::core::Unit> task, std::string ok_text);

  srf_viz::tui::App& app_;
  SlamModel& model_;
  const srf_viz::core::DeviceStatus& loop_;
  std::shared_ptr<SlamConfigReader> reader_;
  SlamConfig config_;
  std::string robot_;  // 구성을 읽은 앱 "이름#id"
  int turn_ = 0;       // 늦게 온 답이 새 값을 덮지 않게
  std::chrono::steady_clock::time_point next_{};
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_nav::viz
