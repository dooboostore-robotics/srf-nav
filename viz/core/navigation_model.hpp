#pragma once
// 주행 화면 모델 (MVVM): 보는 로봇의 slam_status · goal_status, 경유점 목록, 미리 본 경로, 그리고 명령
// (initialpose · 목표 · 경유점 · 미리보기 · 멈추기). 명령은 보는 로봇에게만 가고, 막히는 일은 Bus 작업 스레드에서 → Task.
// 지키는 규칙: SLAM 이 꺼져 (idle) 있으면 initialpose 를 안 보낸다 · 위치를 모르면 (localization 이 아니면) 주행을 안 보낸다.
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_viz/core/map/geometry.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/core/topic_slot.hpp"

namespace srf_viz::core {
class Bus;
class Frames;
class Store;
}  // namespace srf_viz::core

namespace srf_nav::viz {

class NavActions;

class NavigationModel {
 public:
  NavigationModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store);
  ~NavigationModel();
  NavigationModel(const NavigationModel&) = delete;
  NavigationModel& operator=(const NavigationModel&) = delete;

  [[nodiscard]] std::string slam_status() const;  // 보는 로봇 것, 아직 없으면 "idle"
  [[nodiscard]] std::string goal_status() const;  // 비면 ""
  [[nodiscard]] bool localized() const { return slam_status() == "localization"; }
  // 상태 칸 글: 보는 로봇 것. "모두 보기" 에서 로봇이 여럿이면 값마다 몇 대 ("SLAM 여러 로봇: localization 2 · mapping 1")
  [[nodiscard]] std::string slam_text() const;
  [[nodiscard]] std::string goal_text() const;
  // 보는 로봇 (모두 보기면 slam_status 를 낸 로봇 전부) 이 위치를 아나
  [[nodiscard]] bool all_localized() const;

  // 목표로 가는 길 (goal_status 가 가는 중이거나 닿았을 때만 — 모르는 상태면 없음). 경로 (plan) 를 아직 모르면 ratio · remaining 은 NaN
  struct Trip {
    double ratio;      // 온 만큼 0..1
    double remaining;  // 남은 경로 길이 [m]
  };
  [[nodiscard]] std::optional<Trip> trip(const srf_viz::core::Frames& frames);

  // 화면 스레드에서 바로 보낸다. 안 보냈으면 그 이유
  std::optional<std::string> set_initial_pose(srf_viz::core::Pose2 pose);
  srf_viz::core::Task<srf_viz::core::Unit> go(srf_viz::core::Pose2 goal);
  srf_viz::core::Task<srf_viz::core::Unit> preview(srf_viz::core::Pose2 goal);

  [[nodiscard]] const std::vector<srf_viz::core::Pose2>& waypoints() const { return waypoints_; }
  void set_waypoints(std::vector<srf_viz::core::Pose2> waypoints) { waypoints_ = std::move(waypoints); }
  srf_viz::core::Task<srf_viz::core::Unit> go_waypoints();
  srf_viz::core::Task<srf_viz::core::Unit> preview_waypoints();
  srf_viz::core::Task<srf_viz::core::Unit> cancel();

  // 미리 본 경로 (로봇마다) — PathLayer 가 그린다
  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::Path>& preview_path() { return *preview_path_; }

 private:
  [[nodiscard]] srf_engine::msgs::PoseStamped stamped(srf_viz::core::Pose2 pose) const;
  [[nodiscard]] srf_viz::core::Task<srf_viz::core::Unit> refuse(std::string why) const;
  // 모두 보기에서 둘 이상이 낸 값의 "값 N · 값 M" (보는 로봇이 있거나 한 대뿐이면 "") — 빈 값은 empty_as 로 센다
  [[nodiscard]] std::string tally(const srf_viz::core::TopicSlot<srf_engine::msgs::String>& slot, const std::string& empty_as) const;

  srf_viz::core::Bus& bus_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& slam_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& goal_;
  srf_viz::core::TopicSlot<srf_engine::msgs::Path>& plan_;
  // 지금 가는 길 (trip 이 잰다). length = 이번 목표로 가며 본 가장 긴 남은 거리, at = 경로에서 로봇이 있는 점
  struct {
    std::string robot;
    srf_viz::core::Point2 goal;
    double length = 0.0;
    std::shared_ptr<const srf_engine::msgs::Path> plan;
    std::size_t at = 0;
  } trip_;
  std::shared_ptr<srf_viz::core::TopicSlot<srf_engine::msgs::Path>> preview_path_;  // 작업 스레드 일도 붙잡는다
  std::vector<srf_viz::core::Pose2> waypoints_;
  std::shared_ptr<NavActions> actions_;  // 작업 스레드 일이 붙잡는다 (모델이 먼저 사라져도 안전)
};

}  // namespace srf_nav::viz
