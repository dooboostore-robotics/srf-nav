#pragma once
// 주행 탭 (Menu): 오른쪽 = 초기 위치 · 목표 · 경유점 · 미리보기 · 멈추기 + 상태 (SLAM · 목표 · 경유점), 가운데 = 지도 그대로.
// 고르면 지도에 그 도구 (PoseTool · WaypointTool) 를 꽂고 지도로 포커스를 옮긴다 — 찍는 동안 목표 · 경유점이 지도에 바로 보인다. 결과는 알림으로 (창 없이: 기다리는 동안에도 멈추기가 눌린다).
#include "srf_viz/core/lifetime.hpp"
#include "srf_viz/core/map/center_snap.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/tui/menus/menu.hpp"

namespace srf_viz::core {
class Frames;
}
namespace srf_viz::tui {
class App;
}

namespace srf_nav::viz {

class NavigationModel;

// 상태 줄 "목표  ━━━●▸───○  3.2 m" (가는 중이 아니면 상태 글만) — 주행 탭과 개요가 같이 쓴다
[[nodiscard]] srf_viz::tui::Line goal_line(NavigationModel& model, const srf_viz::core::Frames& frames);

class NavigationPage final : public srf_viz::tui::Menu {
 public:
  NavigationPage(srf_viz::tui::App& app, NavigationModel& model);
  [[nodiscard]] srf_viz::tui::Lines center_lines() override;
  [[nodiscard]] bool focus_main_on_enter() const override { return true; }
  void on_leave() override;

 private:
  void pick_initial_pose();
  void pick_goal(bool preview);
  void edit_waypoints();
  void go_waypoints();
  void tell(const std::string& what, const srf_viz::core::Task<srf_viz::core::Unit>& task, std::string done);
  // 경유점 도구로 고치는 중이면 그 점들 (지도에 보이는 것) 을 모델에 옮긴다 — 상태 · G · V 가 같은 점을 쓰게
  void sync_waypoints();
  [[nodiscard]] srf_viz::core::Point2 snapped(srf_viz::core::Point2 at) const;
  // 목표를 찍을 수 있는 곳 (아는 지도 칸 · 지도가 없으면 어디든)
  [[nodiscard]] bool on_known_map(srf_viz::core::Point2 at) const;

  srf_viz::tui::App& app_;
  NavigationModel& model_;
  srf_viz::core::CenterSnap center_snap_;
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_nav::viz
