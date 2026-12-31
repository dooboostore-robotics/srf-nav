#pragma once
// SLAM 모델 (MVVM): 보는 로봇의 slam_status · collision_status 와 SLAM 켜고 끄기 (map_catalog/set_slam_mode). 지도 목록은 srf-map 의 MapCatalogModel
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/core/topic_slot.hpp"

namespace srf_viz::core {
class ServiceService;
class TopicService;
}  // namespace srf_viz::core

namespace srf_nav::viz {

class SlamModel {
 public:
  SlamModel(srf_viz::core::TopicService& topics, srf_viz::core::ServiceService& services);

  [[nodiscard]] std::string slam_status() const;  // 없으면 "idle"
  [[nodiscard]] bool mapping() const { return slam_status() == "mapping"; }
  [[nodiscard]] std::string collision_status() const;
  srf_viz::core::Task<srf_viz::core::Unit> set_mapping(bool on);  // 실패 (거절 · 서비스 없음) 는 Task 의 오류로

 private:
  srf_viz::core::ServiceService& services_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& slam_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& collision_;
};

}  // namespace srf_nav::viz
