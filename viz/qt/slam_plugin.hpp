#pragma once

#include <QObject>

#include <map>
#include <mutex>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/topic.hpp"

#include "srf_viz/qt/viz_plugin.hpp"

class QComboBox;
class QDockWidget;
class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;

namespace srf_nav::viz {

// SLAM / 지도 플러그인: start/stop mapping, map 목록 로드/저장/삭제, 다른 로봇에서 지도 복사, collision 토글.
// 코어 VizWindow는 이 패널을 모른다.
class SlamPlugin final : public QObject, public srf_viz::qt::VizPlugin {
  Q_OBJECT

 public:
  SlamPlugin();
  ~SlamPlugin() override;

  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  void refresh();
  void update_collision_button();
  void open_copy_dialog();  // web importMap: 다른 로봇의 지도를 보는 로봇으로 복사 (map_catalog/get_map_file → put_map_file)
  [[nodiscard]] std::string slam_status_text() const;
  [[nodiscard]] std::string map_status_text() const;

  srf_viz::qt::VizHost* host_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QLabel* mode_label_ = nullptr;
  QLabel* loaded_label_ = nullptr;  // 올라온 지도 (map_name) + origin/id (map_list)
  QPushButton* slam_button_ = nullptr;
  QComboBox* map_combo_ = nullptr;
  QLineEdit* map_name_ = nullptr;
  QLabel* status_label_ = nullptr;  // 버튼 (서비스) 결과만 — map_status 요약은 map_label_
  QLabel* map_label_ = nullptr;
  QPushButton* copy_button_ = nullptr;
  QPushButton* collision_button_ = nullptr;
  QTimer* timer_ = nullptr;
  std::string last_map_status_;
  std::mutex loaded_mutex_;  // 구독 콜백 (다른 스레드) 과 화면이 같이 본다
  std::string loaded_name_;  // 보는 로봇 것
  std::map<std::string, std::string> lists_by_robot_;  // 로봇 이름 → map_list (복사 창이 쓴다)
  srf_engine::Subscription<srf_engine::msgs::String> name_subscription_, list_subscription_;
  bool collision_enabled_ = true;
  bool active_ = false;
};

}  // namespace srf_nav::viz
