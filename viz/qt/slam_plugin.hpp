#pragma once

#include <QObject>

#include <memory>
#include <string>

#include "core/slam_config.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QLabel;
class QPushButton;
class QTimer;

namespace srf_nav::viz {

using srf_map::viz::SlamConfig;
using srf_map::viz::SlamConfigReader;

// SLAM 플러그인: start/stop mapping, collision 토글, 적용된 구성. 저장된 지도는 srf-map 의 "maps" 패널.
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
  [[nodiscard]] std::string slam_status_text() const;

  srf_viz::qt::VizHost* host_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QLabel* mode_label_ = nullptr;
  QPushButton* slam_button_ = nullptr;
  QLabel* status_label_ = nullptr;  // 버튼 (서비스) 결과만
  QPushButton* collision_button_ = nullptr;
  QTimer* timer_ = nullptr;
  QLabel* config_label_ = nullptr;
  std::shared_ptr<SlamConfigReader> config_reader_;
  std::string config_robot_;
  int config_ticks_ = 0;
  bool config_reading_ = false;
  bool collision_enabled_ = true;
  bool active_ = false;
};

}  // namespace srf_nav::viz
