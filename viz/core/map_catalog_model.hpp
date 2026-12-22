#pragma once
// SLAM · 지도 목록 모델 (MVVM): 보는 로봇의 slam_status · map_name · map_status · collision_status · map_list 와
// map_catalog 서비스 (set_slam_mode · load · unload · save · delete). 서비스는 보는 로봇에게, 작업 스레드에서 → Task.
#include <string>
#include <vector>

#include "core/nav_text.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/core/topic_slot.hpp"

namespace srf_viz::core {
class Bus;
class Store;
}  // namespace srf_viz::core

namespace srf_nav::viz {

class MapCatalogModel {
 public:
  MapCatalogModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store);

  [[nodiscard]] std::string slam_status() const;  // 없으면 "idle"
  [[nodiscard]] bool mapping() const { return slam_status() == "mapping"; }
  [[nodiscard]] std::string loaded_map() const;
  [[nodiscard]] std::string map_status() const;
  [[nodiscard]] std::string collision_status() const;
  [[nodiscard]] std::vector<MapEntry> maps() const;  // map_list (JSON 배열) 의 지도들, 이름순

  // 실패 (거절 · 서비스 없음) 는 Task 의 오류로
  srf_viz::core::Task<srf_viz::core::Unit> set_mapping(bool on);
  srf_viz::core::Task<srf_viz::core::Unit> load(std::string name);
  srf_viz::core::Task<srf_viz::core::Unit> unload();
  srf_viz::core::Task<srf_viz::core::Unit> save(std::string name);  // 비면 로봇이 이름을 붙인다
  srf_viz::core::Task<srf_viz::core::Unit> remove(std::string name);

  // 화면이 다시 그릴 때 (목록 · 상태가 바뀌면)
  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::String>& map_list() { return map_list_; }

 private:
  srf_viz::core::Bus& bus_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& slam_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& map_name_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& map_status_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& collision_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& map_list_;
};

}  // namespace srf_nav::viz
