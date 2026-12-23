#include "slam_plugin.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDockWidget>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QMainWindow>
#include <QStatusBar>
#include <QAbstractItemView>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

#include "core/nav_text.hpp"

#include "srf_engine/msgs.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/fill_box.hpp"
#include "srf_viz/qt/map_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"

namespace srf_nav::viz {

using namespace srf_viz::qt;  // the viewer API (VizHost, VizModel, MapView2D, SceneView, key bindings)

namespace {
using srf_engine::net::detail::PublishTargetScope;

// 화면 스레드의 대상 (보는 로봇 — VizModel::set_focus_robot 이 화면 스레드에 건다) 을 작업 스레드에도 건다
template <class Work>
auto to_focus(Work work) {
  return [target = srf_engine::net::detail::publish_target(), work = std::move(work)]() mutable {
    const PublishTargetScope scope(target);
    return work();
  };
}

// 서비스 호출을 작업 스레드로 (원격 로봇이 늦게 답해도 화면이 안 멈춘다): 도는 동안 버튼을 막고 "처리 중", 끝나면 결과 글.
// owner = 버튼 — 패널이 먼저 사라지면 결과는 버린다 (상태 글도 같은 패널에 있다).
template <class Work>
void call_in_background(QPushButton* button, QLabel* status, Work work) {
  button->setEnabled(false);
  status->setText("처리 중 ...");
  run_in_background(button, to_focus(std::move(work)), [button, status](std::optional<QString> text, const std::string& error) {
    button->setEnabled(true);
    status->setText(text ? *text : QString("실패: %1").arg(QString::fromStdString(error)));
  });
}

// 대상 모두에게 차례로 (SLAM 시작/정지 · 지도 load/unload · 충돌 토글 — 웹 rpcTargets 와 같다). 글은 "이름: 결과" 를 줄마다
template <class Work>
void call_for_targets(VizModel& model, QPushButton* button, QLabel* status, Work work) {
  button->setEnabled(false);
  status->setText("처리 중 ...");
  std::vector<std::pair<std::string, srf_engine::net::AppFilter>> targets;
  for (const auto& name : model.targets()) targets.emplace_back(model.app_label(name), srf_engine::net::app_named(name));
  if (targets.empty()) targets.emplace_back(std::string(), srf_engine::net::AppFilter{});
  run_in_background(button, [targets, work = std::move(work)]() mutable {
    QStringList lines;
    for (const auto& [label, filter] : targets) {
      const PublishTargetScope scope(filter);
      QString text;
      try {
        text = work();
      } catch (const std::exception& error) {
        text = QString("실패: %1").arg(error.what());
      }
      lines << (label.empty() ? text : QString::fromStdString(label) + ": " + text);
    }
    return lines.join("\n");
  }, [button, status](std::optional<QString> text, const std::string& error) {
    button->setEnabled(true);
    status->setText(text ? *text : QString("실패: %1").arg(QString::fromStdString(error)));
  });
}

// 대상이 여럿일 때 save · delete · 복사는 ★ 에게만 — 창 상태 줄에 알린다 (웹 noteReferenceOnly)
void note_reference_only(VizHost& host, const char* what) {
  if (host.model().targets().size() < 2) return;
  host.window().statusBar()->showMessage(QString("%1 → ★ %2 에게만").arg(what, QString::fromStdString(host.model().app_label(host.model().focus_robot()))), 4000);
}

// web sendPending 과 같다: 로봇 링크가 잠깐 끊겨도 저장 · 삭제가 사라지지 않게 1 초 간격으로 3 번까지 (result 가 참이면 멈춘다)
template <class Call>
auto with_retries(Call call) {
  for (int tries = 1;; ++tries) {
    try {
      auto response = call();
      if (response.result || tries == 3) return response;
    } catch (const std::exception&) {
      if (tries == 3) throw;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
}

// web map/copy 와 같다: 원본 로봇 (from) 에서 파일을 조각으로 읽어 (get_map_file) 보는 로봇 (to) 에 쓴다 (put_map_file).
// 지도 = map.yaml · map.pgm (꼭) + map.id · markers.yaml · surface.ply · splats.ply · slam_state.bin (있으면). 실패하면 throw
void copy_map_files(srf_engine::Node& node, const std::string& from, const std::string& to, const std::string& name,
                    const std::string& as) {
  using Text = srf_engine::msgs::String;
  const auto call = [&node](const std::string& robot, const char* service, const srf_engine::Json& request) {
    const PublishTargetScope scope(srf_engine::net::app_named(robot));
    return srf_engine::Json::parse(node.call_service<Text, Text>(service, Text{request.dump()}).data).value_or(srf_engine::Json::object());
  };
  for (const std::string file : {"map.yaml", "map.pgm", "map.id", "markers.yaml", "surface.ply", "splats.ply", "slam_state.bin"}) {
    const bool required = file == "map.yaml" || file == "map.pgm";
    for (std::int64_t offset = 0;;) {
      srf_engine::Json get = srf_engine::Json::object();
      get["name"] = name;
      get["file"] = file;
      get["offset"] = offset;
      const auto chunk = call(from, "map_catalog/get_map_file", get);
      if (!chunk["ok"].as_bool()) {
        if (required) throw std::runtime_error(file + " 를 읽지 못했다");
        break;  // 선택 파일은 없으면 건너뛴다
      }
      const auto bytes = srf_engine::base64::decode(chunk["data"].as_string());
      if (!bytes) throw std::runtime_error("base64 가 아니다");
      srf_engine::Json put = srf_engine::Json::object();
      put["name"] = as;
      put["file"] = file;
      put["offset"] = offset;
      put["data"] = chunk["data"];
      offset += static_cast<std::int64_t>(bytes->size());
      const bool last = offset >= chunk["total"].as_int(0) || bytes->empty();
      put["last"] = last;
      if (!call(to, "map_catalog/put_map_file", put)["ok"].as_bool()) throw std::runtime_error(file + " 를 쓰지 못했다");
      if (last) break;
    }
  }
}
}  // namespace

SlamPlugin::SlamPlugin() : VizPlugin({"slam", "SLAM / Map", "1.0", {"slam_status", "map_list"}}) {}
SlamPlugin::~SlamPlugin() { shutdown(); }

void SlamPlugin::initialize(VizHost& host) {
  if (active_) {
    return;
  }
  host_ = &host;
  register_codecs();  // map_catalog calls go to a robot over the peer network
  dock_ = new QDockWidget("SLAM / Map", &host.window());
  dock_->setObjectName("slamDock");
  dock_->setProperty("srfRoute", "targets");  // 패널 머리 줄: SLAM · load · unload · collision 은 대상 모두
  dock_->setProperty("srfRouteNote", "save · delete · 복사는 ★ 에게만");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                     QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* grid = new QGridLayout(panel);
  grid->setContentsMargins(8, 8, 8, 8);
  grid->setHorizontalSpacing(6);
  grid->setVerticalSpacing(5);

  mode_label_ = new QLabel("SLAM: -", panel);
  slam_button_ = new QPushButton("start SLAM", panel);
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
                : QString("slam_mode 실패: %1").arg(QString::fromStdString(target));
    });
  });

  map_combo_ = new QComboBox(panel);
  map_combo_->addItem("(select map)");
  map_combo_->setMinimumWidth(200);
  grid->addWidget(new QLabel("map", panel), 1, 0);
  grid->addWidget(map_combo_, 1, 1, 1, 2);
  auto* load = new QPushButton("load", panel);
  grid->addWidget(load, 1, 3);
  map_combo_->setToolTip("이름 · origin/id — origin: 처음 만든 지도 (안 바뀐다), id: 고칠 때마다 새로");
  // 지도 칸 바로 아래: 다른 로봇의 지도를 이 로봇으로 복사해 온다 (로봇이 여럿일 때만 보인다)
  copy_button_ = new QPushButton("다른 로봇에서 지도 복사해 오기", panel);
  copy_button_->setVisible(false);
  grid->addWidget(copy_button_, 7, 0, 1, 4);
  connect(copy_button_, &QPushButton::clicked, this, &SlamPlugin::open_copy_dialog);
  connect(load, &QPushButton::clicked, this, [this, load] {
    if (host_ == nullptr) {
      return;
    }
    auto* node = &host_->model().node();
    if (map_combo_->currentIndex() <= 0) {
      call_for_targets(host_->model(), load, status_label_, [node] {
        node->call_service<srf_engine::msgs::Empty, srf_engine::msgs::Empty>("map_catalog/unload_map", srf_engine::msgs::Empty{});
        return QString("unloading map (none) ...");
      });
      return;
    }
    const QString name = map_combo_->currentData().toString();
    if (name.isEmpty()) {
      status_label_->setText("select a map first");
      return;
    }
    call_for_targets(host_->model(), load, status_label_, [node, name] {
      const auto response = node->call_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>(
          "map_catalog/load_map", srf_map::LoadMapRequest{name.toStdString()});
      return response.result != srf_map::LoadMapResponse::RESULT_SUCCESS ? QString("load 실패: %1 (%2)").arg(name).arg(response.result)
                                                                        : QString("loading %1 ...").arg(name);
    });
  });

  map_name_ = new QLineEdit(panel);
  map_name_->setPlaceholderText("map name (비우면 map_<날짜시각>)");
  grid->addWidget(map_name_, 2, 0, 1, 3);
  auto* save = new QPushButton("save", panel);
  grid->addWidget(save, 2, 3);
  connect(save, &QPushButton::clicked, this, [this, save] {
    if (host_ != nullptr) note_reference_only(*host_, "save");
    if (host_ == nullptr) {
      return;
    }
    if (map_name_->text().trimmed().isEmpty()) {
      map_name_->setText(QString::fromStdString(default_map_name(std::time(nullptr))));  // web 기본 이름
    }
    const std::string name = map_name_->text().trimmed().toStdString();
    call_in_background(save, status_label_, [node = &host_->model().node(), name] {
      srf_map::SaveMapRequest request;
      request.map_url = name;
      const auto response = with_retries([&] {
        return node->call_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", request);
      });
      return response.result ? QString("saved %1").arg(QString::fromStdString(name + (response.message.empty() ? "" : " — " + response.message)))
                             : QString("save 실패: %1").arg(QString::fromStdString(name));
    });
  });

  auto* unload = new QPushButton("unload", panel);
  auto* remove = new QPushButton("delete", panel);
  grid->addWidget(unload, 3, 0);
  grid->addWidget(remove, 3, 1);
  collision_button_ = new QPushButton("collision ON", panel);
  grid->addWidget(collision_button_, 3, 2, 1, 2);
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
        const PublishTargetScope scope(filter);
        std::string error;
        if (!model->set_parameters("collision_monitor", {{"enabled", target}}, error)) failures += (failures.empty() ? "" : "; ") + error;
      }
      return failures;
    }), [this, target](std::optional<std::string> failure, const std::string& error) {
      collision_button_->setEnabled(true);
      if (failure && failure->empty()) {
        collision_enabled_ = target;
      } else {
        status_label_->setText(QString("collision 설정 실패: %1").arg(QString::fromStdString(failure ? *failure : error)));
      }
      update_collision_button();
    });
  });
  update_collision_button();
  connect(unload, &QPushButton::clicked, this, [this, unload] {
    if (host_ != nullptr) {
      call_for_targets(host_->model(), unload, status_label_, [node = &host_->model().node()] {
        node->call_service<srf_engine::msgs::Empty, srf_engine::msgs::Empty>("map_catalog/unload_map", srf_engine::msgs::Empty{});
        return QString("unloading ...");
      });
    }
  });
  connect(remove, &QPushButton::clicked, this, [this, panel, remove] {
    if (host_ != nullptr) note_reference_only(*host_, "delete");
    if (host_ == nullptr) {
      return;
    }
    const QString name = map_combo_->currentData().toString();
    if (map_combo_->currentIndex() <= 0 || name.isEmpty()) {
      status_label_->setText("select a map to delete");
      return;
    }
    if (QMessageBox::question(panel, "delete map",
                              QString("Delete map \"%1\" ?").arg(name)) != QMessageBox::Yes) {
      return;
    }
    call_in_background(remove, status_label_, [node = &host_->model().node(), name] {
      const auto response = with_retries([&] {
        return node->call_service<srf_map::DeleteMapRequest, srf_map::DeleteMapResponse>(
            "map_catalog/delete_map", srf_map::DeleteMapRequest{name.toStdString()});
      });
      return response.result ? QString("deleted %1").arg(name) : QString("delete 실패: %1").arg(QString::fromStdString(response.message));
    });
  });
  status_label_ = new QLabel("", panel);
  status_label_->setWordWrap(true);
  status_label_->setMinimumHeight(30);
  grid->addWidget(status_label_, 4, 0, 1, 4);
  loaded_label_ = new QLabel("loaded map: -", panel);
  grid->addWidget(loaded_label_, 5, 0, 1, 4);
  map_label_ = new QLabel("map: -", panel);
  map_label_->setWordWrap(true);
  grid->addWidget(map_label_, 6, 0, 1, 4);
  // web 과 같다: 올라온 지도 이름 + origin/id (처음 만든 지도 / 고칠 때마다 새로 — 같으면 같은 내용의 지도).
  // map_list ([{name, origin, id}]) 는 모든 로봇 것을 로봇 이름별로 (복사 창), 이름 · 화면 목록은 보는 로봇 것
  auto* model = &host.model();
  name_subscription_ = model->node().subscribe<srf_engine::msgs::String>(
      "map_name", [this, model](const srf_engine::msgs::String& message) {
        if (!model->from_focus()) return;
        std::lock_guard<std::mutex> lock(loaded_mutex_);
        loaded_name_ = message.data;
      }, srf_engine::QOS_LATCHED);
  list_subscription_ = model->node().subscribe<srf_engine::msgs::String>(
      "map_list", [this](const srf_engine::msgs::String& message) {
        std::lock_guard<std::mutex> lock(loaded_mutex_);
        lists_by_robot_[srf_engine::net::message_origin().name] = message.data;
      }, srf_engine::QOS_LATCHED);

  // 저장할 때 채우기 + 적용된 구성 (web 의 slam_config.js 와 같다): 값의 주인은 노드, 시작 전이면 앱
  fill_ = new QWidget(panel);
  auto* fills = new QVBoxLayout(fill_);
  fills->setContentsMargins(0, 6, 0, 0);
  fill_title_ = new QLabel(fill_);
  fill_3d_ = new FillBox("3D 면", kFill3dHelp, [this](std::string value) { set_fill("fill_holes_3d", value); }, fill_);
  auto* flat = new QWidget(fill_);
  auto* flat_row = new QHBoxLayout(flat);
  flat_row->setContentsMargins(0, 0, 0, 0);
  fill_2d_ = new QComboBox(flat);
  fill_2d_->setAccessibleName("2D 지도");
  flat->setToolTip(kFill2dHelp);
  flat_row->addWidget(new QLabel("2D 지도", flat));
  flat_row->addWidget(fill_2d_, 1);
  connect(fill_2d_, &QComboBox::activated, this, [this] { set_fill("fill_holes_2d", fill_2d_->currentData().toString().toStdString()); });
  fills->addWidget(fill_title_);
  fills->addWidget(fill_3d_);
  fills->addWidget(flat);
  fill_->hide();
  grid->addWidget(fill_, 8, 0, 1, 4);
  config_label_ = new QLabel(panel);
  config_label_->setWordWrap(true);
  config_label_->setTextFormat(Qt::RichText);
  config_label_->setAlignment(Qt::AlignTop);
  auto* scroll = new QScrollArea(panel);  // 노드가 많으면 길다
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setMinimumHeight(160);
  scroll->setWidget(config_label_);
  grid->addWidget(scroll, 9, 0, 1, 4);
  config_reader_ = std::make_shared<SlamConfigReader>(model->node().context());

  grid->setRowStretch(9, 1);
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
  name_subscription_.cancel();
  list_subscription_.cancel();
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

std::string SlamPlugin::map_status_text() const {
  if (host_ == nullptr) {
    return {};
  }
  if (const auto status = host_->model().map_status()) {
    return status->data;
  }
  return {};
}

void SlamPlugin::update_collision_button() {
  if (collision_button_ == nullptr) {
    return;
  }
  collision_button_->setText(collision_enabled_ ? "collision ON" : "collision OFF");
  collision_button_->setStyleSheet(collision_enabled_ ? "background:#1f6b43;" : "background:#7a2a2a;");
}

void SlamPlugin::read_config() {
  if (config_reading_ || !config_reader_) return;
  config_reading_ = true;
  run_in_background(config_label_, [reader = config_reader_, app = config_robot_, fresh = std::exchange(config_fresh_, false)] { return reader->read(app, fresh); },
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

  fill_->setVisible(config.save.has_value());
  if (!config.save) return;
  save_node_ = config.save->node;
  fill_title_->setText(!config.save->faces ? "<b>저장할 때 채우기</b><br>이 앱은 저장할 때 3D 면을 만들지 않는다 (map_mesh_memory_mb 0)" : config.started ? "<b>저장할 때 채우기</b>" : "<b>저장할 때 채우기</b> · 다음 SLAM 에 쓴다");
  fill_3d_->setVisible(config.save->faces);
  fill_2d_->parentWidget()->setVisible(config.save->faces);
  srf_viz::core::FillChoice fill;
  fill.read(config.save->fill_3d, config.save->initial_3d);
  fill_3d_->render(fill);
  if (fill_2d_->view()->isVisible()) return;  // 고르는 중
  const QSignalBlocker blocker(fill_2d_);
  fill_2d_->clear();
  for (const auto& [value, label] : fill_2d_choices(*config.save)) fill_2d_->addItem(QString::fromStdString(label + (value == "surface" ? " — 카메라가 본 면만" : "")), QString::fromStdString(value));
  fill_2d_->setCurrentIndex(fill_2d_->findData(QString::fromStdString(config.save->fill_2d)));
}

void SlamPlugin::set_fill(const std::string& name, const std::string& value) {
  auto filters = host_->model().target_filters();  // 대상 모두 (SLAM 시작과 같다)
  if (filters.empty()) filters.emplace_back();
  fill_->setEnabled(false);
  run_in_background(fill_, [context = &host_->model().node().context(), filters, node = save_node_, name, value] { return set_text_parameter(*context, filters, node, name, value); },
                    [this](std::optional<std::string> failure, const std::string& error) {
                      fill_->setEnabled(true);
                      const std::string why = failure ? *failure : error;
                      status_label_->setText(why.empty() ? QString("저장할 때 채우기를 바꿨다") : QString("채우기 실패: %1").arg(QString::fromStdString(why)));
                      fill_3d_->reset();  // 거절됐으면 칸을 노드의 값으로 되돌린다
                      config_fresh_ = true;
                      read_config();
                    });
}

void SlamPlugin::refresh() {
  if (host_ == nullptr || mode_label_ == nullptr) {
    return;
  }
  const std::string robot = host_->model().focus_robot().empty() ? std::string() : host_->model().app_label(host_->model().focus_robot());
  if (robot != std::exchange(config_robot_, robot)) fill_3d_->reset(), config_ticks_ = 0;
  if (config_label_->isVisible() && config_ticks_++ % 7 == 0) read_config();  // 약 2 초마다, 보일 때만
  const std::string mode = slam_status_text();
  mode_label_->setText(QString("SLAM: %1").arg(QString::fromStdString(mode)));
  slam_button_->setText(mode == "mapping" ? "stop SLAM" : "start SLAM");

  std::string name;
  {
    std::lock_guard<std::mutex> lock(loaded_mutex_);
    name = loaded_name_;
  }
  // web 과 같다: 목록 줄 = 이름 · origin/id (값은 이름)
  const auto list = host_->model().map_list();
  const auto maps = map_entries(list ? list->data : std::string());
  QStringList items{"(select map)"}, names{""};
  for (const auto& map : maps) {
    items << QString::fromStdString(map.name + map_id_text(maps, map.name, false));
    names << QString::fromStdString(map.name);
  }
  bool same = map_combo_->count() == items.size();
  for (int index = 0; same && index < items.size(); ++index) {
    same = map_combo_->itemText(index) == items[index];
  }
  if (!same) {
    const QVariant chosen = map_combo_->currentData();
    const QSignalBlocker blocker(map_combo_);
    map_combo_->clear();
    for (int index = 0; index < items.size(); ++index) {
      map_combo_->addItem(items[index], names[index]);
    }
    const int index = map_combo_->findData(chosen);
    map_combo_->setCurrentIndex(index >= 0 ? index : 0);
  }
  copy_button_->setVisible(host_->model().robot_rows().size() > 1);  // 중계로 붙은 로봇도 원본이 될 수 있다

  loaded_label_->setText("loaded map: " + (name.empty() ? QString("(없음)") : QString::fromStdString(name + map_id_text(maps, name, true))));
  QString status = QString::fromStdString(map_status_text().empty() ? "-" : map_status_text());
  if (const auto map_status = host_->model().map_status()) {
    const std::string text = map_status->data;
    if (text != last_map_status_) {
      last_map_status_ = text;
      if (text == "map unloaded" || text == "no map loaded" || text.rfind("deleted ", 0) == 0) {
        const QSignalBlocker blocker(map_combo_);
        map_combo_->setCurrentIndex(0);
      } else if (text.rfind("loaded ", 0) == 0 || text.rfind("saved ", 0) == 0) {
        QString loaded = QString::fromStdString(text.substr(text.find(' ') + 1));
        const int paren = loaded.indexOf(" (");
        if (paren > 0) {
          loaded = loaded.left(paren);
        }
        const int index = map_combo_->findData(loaded);
        if (index >= 0) {
          const QSignalBlocker blocker(map_combo_);
          map_combo_->setCurrentIndex(index);
        }
        if (text.rfind("loaded ", 0) == 0) {
          host_->map_view().fit_map();  // web 과 같다: load 직후 지도 전체가 보이게
        }
      }
    }
  }
  if (const auto map = host_->model().map()) {
    status += QString(" | map %1x%2").arg(map->info.width).arg(map->info.height);
  } else {
    status += " | map -";
  }
  if (const auto goal = host_->model().goal_status()) {
    status += QString(" | goal: %1").arg(QString::fromStdString(goal->data));
  }
  if (const auto collision = host_->model().collision_status()) {
    const auto enabled = collision_enabled(collision->data);
    if (enabled && *enabled != collision_enabled_) {
      collision_enabled_ = *enabled;
      update_collision_button();
    }
    collision_button_->setToolTip(QString::fromStdString(collision->data));
  }
  map_label_->setText("map: " + status);  // 버튼 결과 글 (status_label_) 은 덮지 않는다
}

void SlamPlugin::open_copy_dialog() {
  if (host_ == nullptr) {
    return;
  }
  const std::string here = host_->model().focus_robot();
  std::vector<std::string> others;
  for (const auto& robot : host_->model().robots()) {
    if (robot != here) others.push_back(robot);
  }
  if (here.empty()) {
    status_label_->setText("지도를 받을 로봇을 먼저 고른다 (위 \"로봇\")");
    return;
  }
  if (others.empty()) {
    status_label_->setText("가져올 다른 로봇이 없다");
    return;
  }
  std::map<std::string, std::string> lists;
  {
    std::lock_guard<std::mutex> lock(loaded_mutex_);
    lists = lists_by_robot_;
  }
  std::vector<std::string> mine;
  for (const auto& map : map_entries(lists[here])) mine.push_back(map.name);

  auto* dialog = new QDialog(dock_);
  dialog->setAttribute(Qt::WA_DeleteOnClose);
  dialog->setWindowTitle(QString("다른 로봇의 지도를 %1 로 복사").arg(QString::fromStdString(here)));
  auto* form = new QFormLayout(dialog);
  auto* robot_pick = new QComboBox(dialog);
  for (const auto& robot : others) robot_pick->addItem(QString::fromStdString(robot));
  auto* map_pick = new QComboBox(dialog);
  auto* name_edit = new QLineEdit(dialog);
  auto* status = new QLabel(dialog);
  status->setWordWrap(true);
  form->addRow("로봇", robot_pick);
  form->addRow("지도", map_pick);
  form->addRow("저장 이름", name_edit);
  form->addRow(status);
  const auto edited = std::make_shared<bool>(false);  // 이름을 손으로 고쳤으면 더 제안하지 않는다
  connect(name_edit, &QLineEdit::textEdited, dialog, [edited] { *edited = true; });
  const auto suggest = [=] {
    if (!*edited) name_edit->setText(QString::fromStdString(suggest_copy_name(map_pick->currentData().toString().toStdString(), mine)));
  };
  const auto fill = [=] {
    const std::string robot = robot_pick->currentText().toStdString();
    const auto maps = map_entries(lists.count(robot) ? lists.at(robot) : std::string());
    map_pick->clear();
    for (const auto& map : maps) {
      map_pick->addItem(QString::fromStdString(map.name + map_id_text(maps, map.name, false)), QString::fromStdString(map.name));
    }
    status->setText(map_pick->count() ? "" : "그 로봇에 지도가 없다");
    suggest();
  };
  connect(robot_pick, &QComboBox::currentIndexChanged, dialog, fill);
  connect(map_pick, &QComboBox::currentIndexChanged, dialog, suggest);
  fill();

  auto* actions = new QHBoxLayout();
  auto* copy_use = new QPushButton("복사하고 사용", dialog);
  auto* copy_only = new QPushButton("복사만", dialog);
  auto* cancel = new QPushButton("취소", dialog);
  actions->addWidget(copy_use);
  actions->addWidget(copy_only);
  actions->addWidget(cancel);
  form->addRow(actions);
  connect(cancel, &QPushButton::clicked, dialog, &QDialog::reject);
  const auto copy = [=, this](bool use) {
    const std::string from = robot_pick->currentText().toStdString();
    const std::string name = map_pick->currentData().toString().toStdString();
    const QString as = name_edit->text().trimmed();
    if (name.empty()) {
      status->setText("복사할 지도를 고른다");
      return;
    }
    if (as.isEmpty() || as.contains('/') || as.contains('\\')) {
      status->setText("저장 이름이 없거나 / 가 들어 있다");
      return;
    }
    if (std::find(mine.begin(), mine.end(), as.toStdString()) != mine.end() &&
        QMessageBox::question(dialog, "copy map", QString("\"%1\" 가 이미 있다. 덮어쓸까?").arg(as)) != QMessageBox::Yes) {
      return;
    }
    for (auto* button : {copy_use, copy_only, cancel}) button->setEnabled(false);
    status->setText("복사하는 중 ... (큰 지도는 시간이 걸린다)");
    // shortcut: 진행 중 창을 닫으면 복사는 끝까지 돌고 결과만 버린다, 취소가 필요하면 copy_map_files 에 멈춤 표시를 넘긴다
    run_in_background(dialog, [node = &host_->model().node(), from, here, name, as = as.toStdString(), use] {
      copy_map_files(*node, from, here, name, as);
      if (use) {
        const PublishTargetScope scope(srf_engine::net::app_named(here));
        const auto response = node->call_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>(
            "map_catalog/load_map", srf_map::LoadMapRequest{as});
        if (response.result != srf_map::LoadMapResponse::RESULT_SUCCESS) {
          throw std::runtime_error("load 실패 (" + std::to_string(response.result) + ")");
        }
      }
      return true;
    }, [=, this](std::optional<bool> done, const std::string& error) {
      if (!done) {
        status->setText(QString("실패: %1").arg(QString::fromStdString(error)));
        for (auto* button : {copy_use, copy_only, cancel}) button->setEnabled(true);
        return;
      }
      if (map_combo_->findData(as) < 0) map_combo_->addItem(as, as);  // 목록이 오기 전에도 골라 둔다
      map_combo_->setCurrentIndex(map_combo_->findData(as));
      status_label_->setText(QString("%1 의 %2 → \"%3\" %4").arg(QString::fromStdString(from), QString::fromStdString(name), as,
                                                                use ? "복사하고 불러왔다" : "복사했다 — load 를 누르면 쓴다"));
      dialog->accept();
    });
  };
  connect(copy_use, &QPushButton::clicked, dialog, [copy] { copy(true); });
  connect(copy_only, &QPushButton::clicked, dialog, [copy] { copy(false); });
  dialog->open();
}

}  // namespace srf_nav::viz
