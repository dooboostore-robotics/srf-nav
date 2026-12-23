#pragma once

#include <QObject>

#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/topic.hpp"

#include "core/slam_config.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QComboBox;
class QDockWidget;
class QLabel;
class QLineEdit;
class QPushButton;
class QTimer;

namespace srf_viz::qt {
class FillBox;
}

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
  void read_config();                   // 적용된 구성 (core/slam_config.hpp) 을 작업 스레드에서 읽는다
  void show_config(const SlamConfig& config);
  void set_fill(const std::string& name, const std::string& value);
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
  srf_viz::qt::FillBox* fill_3d_ = nullptr;  // 저장할 때 채우기
  QComboBox* fill_2d_ = nullptr;
  QWidget* fill_ = nullptr;
  QLabel* fill_title_ = nullptr;
  QLabel* config_label_ = nullptr;
  std::shared_ptr<SlamConfigReader> config_reader_;
  std::string save_node_, config_robot_;
  int config_ticks_ = 0;
  bool config_reading_ = false, config_fresh_ = false;
  std::string last_map_status_;
  std::mutex loaded_mutex_;  // 구독 콜백 (다른 스레드) 과 화면이 같이 본다
  std::string loaded_name_;  // 보는 로봇 것
  std::map<std::string, std::string> lists_by_robot_;  // 로봇 이름 → map_list (복사 창이 쓴다)
  srf_engine::Subscription<srf_engine::msgs::String> name_subscription_, list_subscription_;
  bool collision_enabled_ = true;
  bool active_ = false;
};

}  // namespace srf_nav::viz
