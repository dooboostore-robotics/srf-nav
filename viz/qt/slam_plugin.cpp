#include "slam_plugin.hpp"

#include <QDockWidget>
#include <QFrame>
#include <QGridLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QScrollArea>
#include <QTimer>
#include <QWidget>

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "call_for_targets.hpp"  // srf-map
#include "core/nav_text.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/publish_target_scope.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "srf_viz/qt/translator.hpp"

namespace srf_nav::viz {

using namespace srf_viz::qt;  // the viewer API (VizHost, VizModel, MapView2D, SceneView, key bindings)
using srf_map::viz::call_for_targets;

SlamPlugin::SlamPlugin() : VizPlugin({"slam", "SLAM", "1.0", {"slam_status"}}) {}
SlamPlugin::~SlamPlugin() { shutdown(); }

void SlamPlugin::initialize(VizHost& host) {
  host.add_lang(SRF_NAV_LANG);
  if (active_) {
    return;
  }
  host_ = &host;
  dock_ = new QDockWidget("SLAM", &host.window());
  dock_->setObjectName("slamDock");
  dock_->setProperty("srfRoute", "targets");  // 패널 머리 줄: SLAM · collision 은 대상 모두
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                     QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* grid = new QGridLayout(panel);
  grid->setContentsMargins(8, 8, 8, 8);
  grid->setHorizontalSpacing(6);
  grid->setVerticalSpacing(5);

  mode_label_ = new QLabel("SLAM: -", panel);
  slam_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.slam.start_slam");
  grid->addWidget(mode_label_, 0, 0, 1, 2);
  grid->addWidget(slam_button_, 0, 2, 1, 2);
  connect(slam_button_, &QPushButton::clicked, this, [this] {
    if (host_ == nullptr) {
      return;
    }
    const std::string target = slam_status_text() == "mapping" ? "idle" : "mapping";
    // web · tui 와 같은 길: map_catalog 가 SLAM 노드를 바꾼다
    call_for_targets(host_->model(), slam_button_, status_label_, [node = &host_->model().node(), target] {
      const auto ok = node->call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>(
          "map_catalog/set_slam_mode", srf_engine::msgs::String{target}).data;
      return ok ? QString("slam_mode: %1").arg(QString::fromStdString(target))
                : QObject::tr("srf-nav.slam.slam_mode_not_changed").arg(QString::fromStdString(target));
    });
  });

  collision_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.slam.collision_monitor_on");
  grid->addWidget(collision_button_, 1, 0, 1, 4);
  connect(collision_button_, &QPushButton::clicked, this, [this] {
    if (host_ == nullptr) {
      return;
    }
    const bool target = !collision_enabled_;
    collision_button_->setEnabled(false);
    std::vector<srf_engine::net::AppFilter> filters = host_->model().target_filters();  // 대상 모두
    run_in_background(collision_button_, ([model = &host_->model(), target, filters] {
      std::string failures;
      for (const auto& filter : filters) {
        const srf_engine::net::detail::PublishTargetScope scope(filter);
        std::string error;
        if (!model->set_parameters("collision_monitor", {{"enabled", target}}, error)) failures += (failures.empty() ? "" : "; ") + error;
      }
      return failures;
    }), [this, target](std::optional<std::string> failure, const std::string& error) {
      collision_button_->setEnabled(true);
      if (failure && failure->empty()) {
        collision_enabled_ = target;
      } else {
        status_label_->setText(QObject::tr("srf-nav.slam.collision_monitor_not_changed").arg(QString::fromStdString(failure ? *failure : error)));
      }
      update_collision_button();
    });
  });
  update_collision_button();
  status_label_ = new QLabel("", panel);
  status_label_->setWordWrap(true);
  status_label_->setMinimumHeight(30);
  grid->addWidget(status_label_, 2, 0, 1, 4);

  // 적용된 구성 (web 의 SlamConfigView.ts drawSlamConfig 와 같다)
  config_label_ = new QLabel(panel);
  config_label_->setWordWrap(true);
  config_label_->setTextFormat(Qt::RichText);
  config_label_->setAlignment(Qt::AlignTop);
  auto* scroll = new QScrollArea(panel);  // 노드가 많으면 길다
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setMinimumHeight(160);
  scroll->setWidget(config_label_);
  grid->addWidget(scroll, 3, 0, 1, 4);
  config_reader_ = std::make_shared<SlamConfigReader>(host.model().node().context());

  grid->setRowStretch(3, 1);
  dock_->setWidget(panel);
  host.add_dock(dock_, Qt::RightDockWidgetArea);

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &SlamPlugin::refresh);
  timer_->start(300);
  active_ = true;
  refresh();
}

void SlamPlugin::shutdown() {
  if (!active_) {
    return;
  }
  active_ = false;
  if (timer_ != nullptr) {
    timer_->stop();
  }
  config_reader_.reset();
  if (dock_ != nullptr) {
    dock_->deleteLater();
    dock_ = nullptr;
  }
}

std::string SlamPlugin::slam_status_text() const {
  if (host_ == nullptr) {
    return "idle";
  }
  if (const auto status = host_->model().slam_status()) {
    return status->data;
  }
  return "idle";
}

void SlamPlugin::update_collision_button() {
  if (collision_button_ == nullptr) {
    return;
  }
  srf_viz::qt::say(collision_button_, collision_enabled_ ? srf_viz::i18n::tr_later("srf-nav.slam.collision_monitor_on") : srf_viz::i18n::tr_later("srf-nav.slam.collision_monitor_off"));
  collision_button_->setStyleSheet(collision_enabled_ ? "background:#1f6b43;" : "background:#7a2a2a;");
}

void SlamPlugin::read_config() {
  if (config_reading_ || !config_reader_) return;
  config_reading_ = true;
  run_in_background(config_label_, [reader = config_reader_, app = config_robot_] { return reader->read(app); },
                    [this, app = config_robot_](std::optional<SlamConfig> config, const std::string&) {
                      config_reading_ = false;
                      if (app == config_robot_) show_config(config ? *config : SlamConfig{});
                    });
}

void SlamPlugin::show_config(const SlamConfig& config) {
  using Kind = SlamConfig::Row::Kind;
  QString html = "<table width='100%'>";
  for (const auto& row : config.rows()) {
    const QString left = QString::fromStdString(row.left).toHtmlEscaped(), right = QString::fromStdString(row.right).toHtmlEscaped();
    const QString color = row.attention ? " style='color:#e0a030'" : "";
    if (row.kind == Kind::Note) html += QString("<tr><td colspan='2'%1><small>%2</small></td></tr>").arg(color, left);
    else if (row.kind == Kind::Item) html += QString("<tr><td>%1</td><td align='right'>%2</td></tr>").arg(left, right);
    else html += QString("<tr><td><br><b>%1</b></td><td align='right'%2><br>%3</td></tr>").arg(left, color, right);
  }
  config_label_->setText(html + "</table>");
}

void SlamPlugin::refresh() {
  if (host_ == nullptr || mode_label_ == nullptr) {
    return;
  }
  const std::string robot = host_->model().focus_robot().empty() ? std::string() : host_->model().app_label(host_->model().focus_robot());
  if (robot != std::exchange(config_robot_, robot)) config_ticks_ = 0;
  if (config_label_->isVisible() && config_ticks_++ % 7 == 0) read_config();  // 약 2 초마다, 보일 때만
  const std::string mode = slam_status_text();
  mode_label_->setText(QString("SLAM: %1").arg(QString::fromStdString(mode)));
  srf_viz::qt::say(slam_button_, mode == "mapping" ? srf_viz::i18n::tr_later("srf-nav.slam.stop_slam") : srf_viz::i18n::tr_later("srf-nav.slam.start_slam"));
  if (const auto collision = host_->model().collision_status()) {
    const auto enabled = collision_enabled(collision->data);
    if (enabled && *enabled != collision_enabled_) {
      collision_enabled_ = *enabled;
      update_collision_button();
    }
    collision_button_->setToolTip(QString::fromStdString(collision->data));
  }
}

}  // namespace srf_nav::viz
