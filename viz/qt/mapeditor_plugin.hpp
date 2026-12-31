#pragma once

#include <QObject>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "core/map_image.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QComboBox;
class QLabel;
class QPlainTextEdit;
class QSpinBox;
class QTimer;
class QWidget;

namespace srf_nav::viz {

class MapCanvas;

// 지도 편집기 (web MapEditorPlugin.ts 와 같은 기능): map_catalog 의 지도를 불러와 셀을 칠하고, 덮어쓰기 (원본은 map.pgm.bak)
// 또는 새 이름으로 저장한다. map.yaml 도 같이 고치고, 로봇 출발 위치 마커 (start) 를 놓는다.
class MapEditorPlugin final : public QObject, public srf_viz::qt::VizPlugin {
  Q_OBJECT

 public:
  MapEditorPlugin();
  ~MapEditorPlugin() override;

  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  void refresh_list();
  template <class Work, class Done>
  void call(Work work, Done done);
  void open_map();
  void save(const std::string& name, bool overwrite);
  void save_as();
  void delete_map();
  void set_status(const QString& text);

  srf_viz::qt::VizHost* host_ = nullptr;
  QWidget* tab_ = nullptr;
  MapCanvas* canvas_ = nullptr;
  QComboBox* map_combo_ = nullptr;
  QPlainTextEdit* yaml_ = nullptr;
  QLabel* status_ = nullptr;
  QTimer* timer_ = nullptr;
  std::string name_;  // 열어 둔 지도
  std::string list_text_;
  bool yaml_dirty_ = false;
  bool active_ = false;
};

}  // namespace srf_nav::viz
