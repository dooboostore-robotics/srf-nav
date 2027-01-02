#include "navigation_plugin.hpp"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QDockWidget>
#include <QGridLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPointer>
#include <QPushButton>
#include <QStatusBar>
#include <QMainWindow>
#include <QTimer>
#include <QStringList>
#include <QWidget>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>

#include "core/nav_text.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/app_overlays.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/key_bindings.hpp"
#include "srf_viz/qt/map_view.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "srf_viz/qt/translator.hpp"

namespace srf_nav::viz {

using namespace srf_viz::qt;  // the viewer API (VizHost, VizModel, MapView2D, SceneView, key bindings)

// The nav2 action clients (formerly in VizModel). 부르는 함수는 답을 기다린다: 작업 스레드에서 부른다 (run_in_background 가 shared_ptr 로 쥔다)
struct NavigationPlugin::Actions {
  using NavClient = srf_engine::ActionClient<NavigateToPoseGoal, NavigateToPoseFeedback, NavigateToPoseResult>;
  using ThroughClient = srf_engine::ActionClient<NavigateThroughPosesGoal, NavigateThroughPosesFeedback, NavigateThroughPosesResult>;
  using PathClient = srf_engine::ActionClient<ComputePathToPoseGoal, ComputePathToPoseFeedback, ComputePathToPoseResult>;
  using PathThroughClient =
      srf_engine::ActionClient<ComputePathThroughPosesGoal, ComputePathThroughPosesFeedback, ComputePathThroughPosesResult>;

  explicit Actions(srf_engine::Context& context)
      : nav_client(context, NAVIGATE_TO_POSE_ACTION),
        through_client(context, NAVIGATE_THROUGH_POSES_ACTION),
        path_client(context, COMPUTE_PATH_TO_POSE_ACTION),
        path_through_client(context, COMPUTE_PATH_THROUGH_POSES_ACTION) {}

  // 안 받으면 rejected 를 던진다. sent = 누른 때의 stops: 그 뒤에 취소를 눌렀으면 보내지 않고, 이미 받아들여졌으면 그 목표를 취소한다
  template <class Client, class Goal>
  void send(Client& client, const Goal& goal, int sent, const char* rejected) {
    if (stops != sent) return;
    const auto handle = client.send_goal(goal);
    if (!handle->accepted()) throw std::runtime_error(srf_viz::tr(rejected));
    if (stops != sent) handle->cancel();
  }

  void go(const srf_engine::msgs::PoseStamped& goal, bool preview, int sent) {
    if (preview) send(path_client, ComputePathToPoseGoal{goal, {}, "", false}, sent, "srf-nav.navigation.compute_path_to_pose_rejected");
    else send(nav_client, NavigateToPoseGoal{goal, ""}, sent, "srf-nav.navigation.navigate_to_pose_rejected_the");  // 가던 목표 (경유점 포함) 는 bt_navigator 가 새것으로 바꾼다
  }

  void go(const std::vector<srf_engine::msgs::PoseStamped>& goals, bool preview, int sent) {
    if (preview) send(path_through_client, ComputePathThroughPosesGoal{goals, {}, "", false}, sent, "srf-nav.navigation.compute_path_through_poses_rejected");
    else send(through_client, NavigateThroughPosesGoal{goals, ""}, sent, "srf-nav.navigation.navigate_through_poses_rejected_the");
  }

  // 그 로봇의 이동 목표를 모두 (누가 보냈든). 취소한 것이 있으면 true
  bool cancel(const srf_engine::net::AppFilter& to) {
    const bool single = nav_client.cancel_all_goals(to);
    const bool canceled = through_client.cancel_all_goals(to) || single;
    try {
      path_through_client.send_goal(ComputePathThroughPosesGoal{}, {}, to);  // 목표 0 개 = 미리보기 경로도 지운다
    } catch (const std::exception&) {  // planner_server 가 없는 App: 지울 경로도 없다
    }
    return canceled;
  }

  std::atomic<int> stops{0};  // 취소를 누른 횟수
  NavClient nav_client;
  ThroughClient through_client;
  PathClient path_client;
  PathThroughClient path_through_client;
};

NavigationPlugin::NavigationPlugin()
    : VizPlugin({"navigation", "srf-nav.common.navigation", "1.0", {"slam_status", "map_status", "tf"}}) {}
NavigationPlugin::~NavigationPlugin() { shutdown(); }

void NavigationPlugin::initialize(VizHost& host) {
  host.add_lang(SRF_NAV_LANG);
  if (active_) {
    return;
  }
  host_ = &host;
  for (const char* key : {"global_costmap", "local_costmap"}) host.add_display_tool(key);
  if (auto* overlays = host.app_overlays())
    for (const auto layer : {AppOverlays::kPlan, AppOverlays::kLocalPlan}) overlays->add_column(layer);
  register_codecs();  // goals go to a robot over the peer network
  actions_ = std::make_shared<Actions>(host.model().node().context());
  dock_ = new QDockWidget(srf_viz::i18n::english("srf-nav.common.navigation"), &host.window());
  dock_->setObjectName("navigationDock");
  dock_->setProperty("srfRoute", "targets");  // 패널 머리 줄: 취소 / 정지는 대상 모두
  dock_->setProperty("srfRouteNote", srf_viz::i18n::tr_later("srf-nav.navigation.goals_initialpose_waypoints_only_to"));
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                     QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* grid = new QGridLayout(panel);
  grid->setContentsMargins(8, 8, 8, 8);
  grid->setHorizontalSpacing(6);
  grid->setVerticalSpacing(5);

  const auto section = [&](int row, const char* text) {
    auto* label = srf_viz::qt::say(new QLabel(panel), text);
    label->setStyleSheet("color:#8f9bb0;");
    grid->addWidget(label, row, 0, 1, 4);
  };

  // ---- 위치 ----
  section(0, srf_viz::i18n::tr_later("srf-nav.navigation.position_localization"));
  pose_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.initialpose_estimate");
  auto* cancel = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.cancel_stop");
  grid->addWidget(pose_button_, 1, 0, 1, 2);
  grid->addWidget(cancel, 1, 2, 1, 2);
  connect(pose_button_, &QPushButton::clicked, this, [this] {
    if (active_tool_ != "initialpose" && slam_status_text() == "idle") {  // web 과 같다: 켜기 전에 막는다
      srf_viz::qt::say(status_, "srf-nav.navigation.load_a_map_first_localization");
      set_tool("");
      return;
    }
    set_tool(active_tool_ == "initialpose" ? "" : "initialpose");
  });
  connect(cancel, &QPushButton::clicked, this, [this] {
    host_->model().publish_cmd_vel(0.0, 0.0);  // 정지는 대상 모두에게. 답을 기다릴 것이 없으니 먼저
    cancel_navigation(true);
    drop_goals();
  });

  // ---- 단일 목표 ----
  section(2, srf_viz::i18n::tr_later("srf-nav.navigation.one_goal_click_the_map"));
  preview_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.preview_path");
  move_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.go");
  grid->addWidget(preview_button_, 3, 0, 1, 2);
  grid->addWidget(move_button_, 3, 2, 1, 2);
  // 3D 탭에 놓아 둔 목표 (draft: 누르고 끌기 = 놓기 + 방향, 표식 끌기 = 옮기기 · Shift 높이 · Ctrl 방향) 가 있으면 같은 버튼이 그것을 보낸다
  const auto single = [this](bool preview) {
    follow_app();
    single_preview_ = preview;
    if (const auto& goal = host_->scene().goal(); goal && goal->draft) {
      send_draft();
    } else if (!draft_sent_.isValid() || draft_sent_.hasExpired(600)) {  // 두 번 누르기: 보낸 바로 뒤의 것은 모드를 다시 켜지 않는다
      set_tool(active_tool_ == "goal" ? "" : "goal");
    }
  };
  connect(preview_button_, &QPushButton::clicked, this, [single] { single(true); });
  connect(move_button_, &QPushButton::clicked, this, [single] { single(false); });

  // ---- 멀티 목표 ----
  section(4, srf_viz::i18n::tr_later("srf-nav.navigation.several_goals_waypoints"));
  multi_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.add_waypoints");
  clear_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.clear");
  multi_preview_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.preview_path");
  multi_go_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.start");
  grid->addWidget(multi_button_, 5, 0, 1, 2);
  grid->addWidget(clear_button_, 5, 2, 1, 2);
  grid->addWidget(multi_preview_button_, 6, 0, 1, 2);
  grid->addWidget(multi_go_button_, 6, 2, 1, 2);
  connect(multi_button_, &QPushButton::clicked, this,
          [this] { set_tool(active_tool_ == "multi" ? "" : "multi"); });
  connect(multi_preview_button_, &QPushButton::clicked, this, [this] { publish_multi(true); });
  connect(multi_go_button_, &QPushButton::clicked, this, [this] { publish_multi(false); });
  connect(clear_button_, &QPushButton::clicked, this, [this] {
    multi_goals_.clear();
    sync_waypoints();
    update_multi_label();
    srf_viz::qt::say(status_, "srf-nav.navigation.waypoints_cleared");
    cancel_navigation(false);
    update_buttons();
  });

  multi_label_ = new QLabel(panel);
  srf_viz::qt::on_language(multi_label_, [this] { update_multi_label(); });
  multi_label_->setWordWrap(true);
  grid->addWidget(multi_label_, 7, 0, 1, 4);

  status_ = new QLabel("", panel);
  status_->setWordWrap(true);
  status_->setMinimumHeight(28);
  grid->addWidget(status_, 8, 0, 1, 4);
  hint_ = new QLabel(panel);  // web 과 같다: 고른 모드에서 지도 · 3D 탭을 어떻게 누르는지
  hint_->setWordWrap(true);
  hint_->setStyleSheet("color:#8f9bb0;");
  grid->addWidget(hint_, 9, 0, 1, 4);

  // ---- costmap ----
  section(10, "COSTMAP (inflation / scaling)");
  const auto add_spin = [&](int row, int column, const QString& text, double value,
                            double minimum, double maximum, double step) {
    grid->addWidget(new QLabel(text, panel), row, column);
    auto* spin = new QDoubleSpinBox(panel);
    spin->setDecimals(2);
    spin->setRange(minimum, maximum);
    spin->setSingleStep(step);
    spin->setValue(value);
    grid->addWidget(spin, row, column + 1);
    return spin;
  };
  global_inflation_ = add_spin(11, 0, "g infl (m)", 0.55, 0.05, 2.0, 0.05);
  global_scaling_ = add_spin(11, 2, "g scale", 3.0, 0.5, 10.0, 0.5);
  local_inflation_ = add_spin(12, 0, "l infl (m)", 0.55, 0.05, 2.0, 0.05);
  local_scaling_ = add_spin(12, 2, "l scale", 3.0, 0.5, 10.0, 0.5);
  local_width_ = add_spin(13, 0, "l width (m)", 4.0, 1.0, 20.0, 0.5);
  local_height_ = add_spin(13, 2, "l height (m)", 4.0, 1.0, 20.0, 0.5);
  costmap_apply_ = srf_viz::qt::say(new QPushButton(panel), "srf-nav.navigation.apply_costmap");
  grid->addWidget(costmap_apply_, 14, 0, 1, 4);
  connect(costmap_apply_, &QPushButton::clicked, this, [this] { apply_costmap_params(); });
  costmap_label_ = new QLabel("-", panel);
  costmap_label_->setWordWrap(true);
  grid->addWidget(costmap_label_, 15, 0, 1, 4);
  int plugin_row = 16;
  for (const auto& [node, label] : {std::pair{"planner_server", srf_viz::i18n::tr_later("srf-nav.navigation.planner")}, std::pair{"controller_server", srf_viz::i18n::tr_later("srf-nav.navigation.controller")}}) {
    auto* box = new QComboBox(panel);
    box->setObjectName(node);
    box->setMinimumContentsLength(12);
    box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    auto* note = new QLabel(panel);
    note->setWordWrap(true);
    grid->addWidget(srf_viz::qt::say(new QLabel(panel), label), plugin_row, 0);
    grid->addWidget(box, plugin_row, 1, 1, 3);
    grid->addWidget(note, plugin_row + 1, 0, 1, 4);
    plugin_row += 2;
    plugin_boxes_.push_back({node, box, note});
    connect(box, qOverload<int>(&QComboBox::activated), this, [this, box, node = std::string(node)](int) { set_plugin(node, box->currentData().toString().toStdString()); });
  }

  dock_->setWidget(panel);
  srf_viz::qt::on_language(hint_, [this] { update_buttons(), plugins_loaded_ = false; });  // 고른 모드의 " *" 와 안내
  host.add_dock(dock_, Qt::RightDockWidgetArea);

  connect(&host.scene(), &SceneView::tool_pose, this,
          [this](double x, double y, double yaw) { handle_tool_pose(x, y, yaw, false); });
  connect(&host.map_view(), &MapView2D::tool_pose, this,
          [this](double x, double y, double yaw) { handle_tool_pose(x, y, yaw, true); });
  connect(&host.scene(), &SceneView::tool_changed, this, [this](const QString&) { update_buttons(); });
  connect(&host.scene(), &SceneView::goal_draft_changed, this, [this] { update_buttons(); });
  connect(&host.scene(), &SceneView::goal_send_requested, this, [this] { send_draft(); });
  connect(&host.map_view(), &MapView2D::tool_changed, this, [this](const QString&) { update_buttons(); });
  // web 과 같다: localization 인데 아직 map→odom 이 없으면 2D 지도 왼쪽 위에 안내 (플러그인이 먼저 사라져도 overlay 는 남으니 QPointer 로 본다)
  host.map_view().add_overlay([self = QPointer<NavigationPlugin>(this)](QPainter& painter, const auto&, double) {
    if (!self || !self->active_ || self->slam_status_text() != "localization" ||
        self->host_->model().tf_buffer().can_transform("map", "odom")) {
      return;
    }
    QFont font = painter.font();
    font.setPixelSize(13);
    painter.setFont(font);
    painter.setPen(QColor(255, 179, 107, 242));
    painter.drawText(QPointF(14, 50), QObject::tr("srf-nav.navigation.localizing_set_it_right_away"));
  });
  qApp->installEventFilter(this);
  active_ = true;
  update_buttons();
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &NavigationPlugin::tick);
  timer_->start(300);
  tick();
}

void NavigationPlugin::tick() {
  if (host_ == nullptr || !active_) {
    return;
  }
  // web 은 응답이 올 때까지 기다린다 — 여기서는 서비스가 보일 때까지 다시 부른다 (한 번 읽으면 그만)
  follow_app();
  if (!costmap_loaded_ && !costmap_asking_) load_costmap_params();
  if (!plugins_loaded_ && !plugins_asking_) load_plugins();
  if (const auto goal = host_->model().goal_status(); goal && goal->data != last_goal_status_) {
    last_goal_status_ = goal->data;
    status_->setText(QString::fromStdString(goal->data));  // web 의 goal 줄: 버튼 결과와 goal_status 를 같은 자리에
  }
  update_multi_label();
  update_hint();
}

// ★ 이 바뀌면 그 App 의 목록으로. 앞 App 의 늦은 답은 버린다
void NavigationPlugin::follow_app() {
  if (const auto app = host_->model().focus_robot(); app != asked_app_) {
    if (!asked_app_.empty()) drop_goals();
    asked_app_ = app, plugins_loaded_ = plugins_asking_ = costmap_asking_ = false, ++plugins_turn_;
    for (const auto& box : plugin_boxes_) box.box->setEnabled(false);  // 읽을 때까지: 앞 App 의 것을 이 App 에게 고르지 않게
  }
}

// 고르던 것을 모두 지운다 (모드 · 경유점 · 놓아 둔 목표와 표식): 정지한 뒤나 다른 로봇에게 남은 것이 나가지 않게
void NavigationPlugin::drop_goals() {
  multi_goals_.clear();
  sync_waypoints();
  update_multi_label();
  host_->scene().set_goal(std::nullopt);
  host_->map_view().set_goal(std::nullopt);
  if (active_tool_.empty()) update_buttons();  // 다른 플러그인의 도구는 그대로
  else set_tool("");
}

void NavigationPlugin::update_hint() {
  if (hint_ == nullptr) {
    return;
  }
  if (active_tool_ == "initialpose") {
    srf_viz::qt::say(hint_, "srf-nav.navigation.press_and_drag_on_the");
  } else if (active_tool_ == "goal") {
    hint_->setText((single_preview_ ? QObject::tr("srf-nav.navigation.click_the_map_only_plans") : QObject::tr("srf-nav.navigation.click_the_map_goes_to")) +
                   " · " + QObject::tr("srf-nav.navigation.3d_view_press_and_drag"));
  } else if (active_tool_ == "multi") {
    srf_viz::qt::say(hint_, "srf-nav.navigation.click_the_map_adds_a");
  } else {
    srf_viz::qt::say(hint_, "srf-nav.navigation.choose_a_mode_position_one");
  }
}

// web 과 같다: 목록 · 지금 것은 서버의 <노드>/list_plugins 가 말한다 (글 규칙은 core/nav_text.hpp plugin_choice)
void NavigationPlugin::load_plugins() {
  const auto* peer = host_->model().node().context().peer_network();
  if (peer != nullptr) {  // peer discovery 전에는 묻지 않는다
    const auto services = peer->remote_services();
    if (std::find(services.begin(), services.end(), "planner_server/list_plugins") == services.end()) {
      return;
    }
  }
  plugins_asking_ = true, plugins_loaded_ = true;  // 묻는 사이에 다시 읽으라고 하면 (언어) plugins_loaded_ 가 꺼진다: 답이 온 뒤 다시 묻는다
  using Answers = std::vector<std::pair<PluginChoice, std::string>>;  // 상자마다 답 · 못 읽은 까닭
  std::vector<std::string> nodes;
  for (const auto& box : plugin_boxes_) nodes.push_back(box.node);
  run_in_background(this, [&node = host_->model().node(), nodes] {
    Answers answers;
    for (const auto& name : nodes) {
      try {
        answers.push_back({plugin_choice(node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(name + "/list_plugins", {}).data), ""});
      } catch (const std::exception& error) {
        answers.push_back({{}, srf_engine::i18n::local_message(error)});
      }
    }
    return answers;
  }, [this, turn = ++plugins_turn_](std::optional<Answers> answers, const std::string&) {
    if (!active_) return;
    follow_app();
    if (turn != plugins_turn_) return;
    plugins_asking_ = false;
    for (std::size_t i = 0; answers && i < answers->size(); ++i) {
      const auto& [choice, error] = (*answers)[i];
      const auto& [node, box, note] = plugin_boxes_[i];
      if (!error.empty()) {
        box->setEnabled(false);
        note->setText(QString::fromStdString(srf_viz::i18n::text("srf-nav.navigation.cannot_read", error.c_str())));
        continue;
      }
      box->clear();
      for (const auto& [value, text] : choice.options) box->addItem(QString::fromStdString(text), QString::fromStdString(value));
      box->setCurrentIndex(box->findData(QString::fromStdString(choice.current)));
      box->setEnabled(!choice.current.empty());
      note->setText(choice.description.empty() ? QString() : QObject::tr(choice.description.c_str()));
    }
  });
}

// 고른 것으로 바꾼다 (<노드>/set_plugin — 달리는 중에도). 플러그인은 로봇마다 다르니 기준 ★ 에게만
void NavigationPlugin::set_plugin(const std::string& node, const std::string& plugin) {
  follow_app();
  plugins_asking_ = true;  // 바꾸는 동안은 묻지 않는다
  for (const auto& box : plugin_boxes_) box.box->setEnabled(false);
  run_in_background(this, [&caller = host_->model().node(), node, plugin] {
    const auto answer = srf_engine::Json::parse(caller.call_service<srf_engine::msgs::String, srf_engine::msgs::String>(node + "/set_plugin", {plugin}).data);
    if (!answer) return std::string("?");
    return (*answer)["ok"].as_bool() ? std::string() : (*answer)["error"].as_string();
  }, [this, turn = ++plugins_turn_](std::optional<std::string> refused, const std::string& failure) {  // 그 앞에 물은 목록은 버린다: 바꾸기 전의 것이다
    if (!active_) return;
    follow_app();
    if (turn != plugins_turn_) return;
    if (const std::string error = refused.value_or(failure); !error.empty()) status_->setText(QString::fromStdString(srf_viz::i18n::text("srf-nav.navigation.not_switched", error.c_str())));
    plugins_asking_ = plugins_loaded_ = false;  // 다시 읽는다
  });
}

void NavigationPlugin::load_costmap_params() {
  // peer discovery가 끝나기 전에는 묻지 않는다.
  const auto* peer = host_->model().node().context().peer_network();
  if (peer != nullptr) {
    const auto services = peer->remote_services();
    if (services.empty() ||
        std::find(services.begin(), services.end(), "global_costmap/get_parameters") ==
            services.end()) {
      return;
    }
  }
  static constexpr std::array<std::pair<const char*, const char*>, 6> kParameters{{{"global_costmap", "inflation_radius"}, {"global_costmap", "cost_scaling_factor"},
      {"local_costmap", "inflation_radius"}, {"local_costmap", "cost_scaling_factor"}, {"local_costmap", "width"}, {"local_costmap", "height"}}};
  costmap_asking_ = true;
  run_in_background(this, [&model = host_->model()] {
    std::array<std::optional<srf_engine::ParamValue>, 6> values;
    for (std::size_t i = 0; i < values.size(); ++i) values[i] = model.get_parameter(kParameters[i].first, kParameters[i].second);
    return values;
  }, [this, app = asked_app_](std::optional<std::array<std::optional<srf_engine::ParamValue>, 6>> values, const std::string&) {
    if (!active_) return;
    follow_app();
    if (app != asked_app_) return;
    costmap_asking_ = false, costmap_loaded_ = true;
    const std::array<QDoubleSpinBox*, 6> spins{global_inflation_, global_scaling_, local_inflation_, local_scaling_, local_width_, local_height_};
    for (std::size_t i = 0; values && i < spins.size(); ++i) {
      const auto& value = (*values)[i];
      if (spins[i] != nullptr && value && std::holds_alternative<double>(*value)) spins[i]->setValue(std::get<double>(*value));
    }
  });
}

void NavigationPlugin::shutdown() {
  if (!active_) {
    return;
  }
  active_ = false;
  qApp->removeEventFilter(this);
  if (timer_ != nullptr) {
    timer_->stop();
  }
  if (host_ != nullptr) {
    set_tool("");
    multi_goals_.clear();
    sync_waypoints();
  }
  if (dock_ != nullptr) {
    dock_->deleteLater();
    dock_ = nullptr;
  }
}

void NavigationPlugin::set_tool(const std::string& tool) {
  active_tool_ = (tool == "initialpose" || tool == "goal" || tool == "multi") ? tool : std::string{};
  if (host_ != nullptr) {
    host_->scene().set_tool(active_tool_);
    host_->map_view().set_tool(active_tool_);
  }
  update_buttons();
}

void NavigationPlugin::update_buttons() {
  if (pose_button_ == nullptr) {
    return;
  }
  const auto style = [](QPushButton* button, const QString& text, bool active) {
    button->setText(text + (active ? " *" : ""));
    button->setStyleSheet(active ? "background:#8a5a1a;" : "");
  };
  style(pose_button_, QObject::tr("srf-nav.navigation.initialpose_estimate"), active_tool_ == "initialpose");
  const bool goal_tool = active_tool_ == "goal";
  style(preview_button_, QObject::tr("srf-nav.navigation.preview_path"), goal_tool && single_preview_);
  style(move_button_, QObject::tr("srf-nav.navigation.go"), goal_tool && !single_preview_);
  style(multi_button_, QObject::tr("srf-nav.navigation.add_waypoints"), active_tool_ == "multi");
  if (multi_preview_button_ != nullptr) {
    const bool has = !multi_goals_.empty();
    multi_preview_button_->setEnabled(has);
    multi_go_button_->setEnabled(has);
    clear_button_->setEnabled(has);
  }
  update_hint();
}

void NavigationPlugin::sync_waypoints() {
  if (host_ == nullptr) {
    return;
  }
  host_->scene().set_waypoints(multi_goals_);
  host_->map_view().set_waypoints(multi_goals_);
}

void NavigationPlugin::update_multi_label() {
  if (multi_label_ == nullptr) {
    return;
  }
  // web 과 같다: localization 이 아니면 SLAM 모드를 붙인다 (보내기가 막히는 까닭)
  const std::string slam = slam_status_text();
  const QString suffix = slam == "localization" ? QString() : QString(" · SLAM: %1").arg(QString::fromStdString(slam));
  if (multi_goals_.empty()) {
    multi_label_->setText(QObject::tr("srf-nav.navigation.waypoints").arg(0) + suffix);
    return;
  }
  QStringList parts;
  for (std::size_t index = 0; index < multi_goals_.size(); ++index) {
    parts << QString("#%1 (%2, %3)")
                 .arg(index + 1)
                 .arg(std::get<0>(multi_goals_[index]), 0, 'f', 2)
                 .arg(std::get<1>(multi_goals_[index]), 0, 'f', 2);
  }
  multi_label_->setText(QObject::tr("srf-nav.navigation.waypoints").arg(multi_goals_.size()) + suffix + "  " + parts.join("  "));
}

void NavigationPlugin::remove_last_multi_goal() {
  if (multi_goals_.empty()) {
    return;
  }
  multi_goals_.pop_back();
  sync_waypoints();
  update_multi_label();
  update_buttons();
}

bool NavigationPlugin::eventFilter(QObject* watched, QEvent* event) {
  (void)watched;
  if (!active_ || event->type() != QEvent::KeyPress) {
    return false;
  }
  auto* key = static_cast<QKeyEvent*>(event);
  if (qwerty_key(key) != Qt::Key_Backspace) {
    return false;
  }
  QWidget* focus = QApplication::focusWidget();
  const bool text_input = qobject_cast<QLineEdit*>(focus) != nullptr ||
                          qobject_cast<QAbstractSpinBox*>(focus) != nullptr;
  if (text_input || active_tool_ != "multi" || multi_goals_.empty()) {  // web 과 같다: 웨이포인트 모드에서만
    return false;
  }
  remove_last_multi_goal();
  return true;
}

std::string NavigationPlugin::slam_status_text() const {
  if (host_ == nullptr) {
    return "idle";
  }
  if (const auto status = host_->model().slam_status()) {
    return status->data;
  }
  return "idle";
}

void NavigationPlugin::handle_tool_pose(double x, double y, double yaw, bool from_map) {
  if (active_tool_.empty()) return;  // 다른 플러그인의 도구
  follow_app();
  if (!from_map && host_->model().fixed_frame() != "map") {
    try {
      const srf_engine::msgs::TransformStamped transform =
          host_->model().tf_buffer().lookup_transform("map", host_->model().fixed_frame());
      const double offset = srf_engine::math::yaw_of(transform.transform.rotation);
      const double c = std::cos(offset);
      const double s = std::sin(offset);
      const double px = x;
      const double py = y;
      x = transform.transform.translation.x + c * px - s * py;
      y = transform.transform.translation.y + s * px + c * py;
      yaw = std::atan2(std::sin(offset + yaw), std::cos(offset + yaw));
      from_map = true;
    } catch (const srf_tf::TransformException&) {
      srf_viz::qt::say(status_, "srf-nav.navigation.no_map_tf_do_initialpose");
      return;
    }
  }
  if (active_tool_ == "multi") {
    multi_goals_.emplace_back(x, y, yaw);
    sync_waypoints();
    update_multi_label();
    update_buttons();
    return;
  }
  if (active_tool_ == "initialpose") {
    if (slam_status_text() == "idle") {
      srf_viz::qt::say(status_, "srf-nav.navigation.load_a_map_first_localization");
      set_tool("");
      return;
    }
    publish_initial_pose(x, y, yaw);
  } else if (active_tool_ == "goal") {
    send_goal(x, y, yaw, single_preview_);
  }
  set_tool("");
}

namespace {
// 대상이 여럿일 때: 목표 · initialpose · 경유점은 ★ 에게만 간다 — 상태 글에 붙이고 창 상태 줄에도 (웹 noteReferenceOnly)
QString reference_only(VizHost& host, const QString& text) {
  auto& model = host.model();
  if (model.targets().size() < 2) return text;
  const QString note = QObject::tr("srf-nav.navigation.only").arg(text, QString::fromStdString(model.app_label(model.focus_robot())));
  host.window().statusBar()->showMessage(note, 4000);
  return note;
}
}  // namespace

void NavigationPlugin::publish_initial_pose(double x, double y, double yaw) {
  srf_engine::msgs::Pose pose;
  pose.position = {x, y, 0.0};
  pose.orientation = srf_engine::math::from_yaw(yaw);
  srf_engine::msgs::PoseWithCovarianceStamped message;
  message.header = srf_engine::msgs::Header{host_->model().node().now(), "map"};
  message.pose.pose = pose;
  message.pose.covariance[0] = 0.25;
  message.pose.covariance[7] = 0.25;
  message.pose.covariance[35] = 0.0685;
  host_->model().node().publish("initialpose", message, srf_engine::QOS_DEFAULT);
  status_->setText(reference_only(*host_, QString("initialpose (%1, %2, %3deg)")
                                              .arg(x, 0, 'f', 2)
                                              .arg(y, 0, 'f', 2)
                                              .arg(yaw * 180.0 / 3.141592653589793, 0, 'f', 0)));
}

void NavigationPlugin::send_draft() {
  follow_app();
  const auto goal = host_->scene().goal();
  if (!goal || !goal->draft) return;
  send_goal(goal->x, goal->y, goal->yaw, single_preview_, goal->z, [this, goal, preview = single_preview_] {
    if (preview) {
      host_->scene().set_goal(goal);  // 미리보기: 경로만 보고 목표는 놓인 채 남는다 (이어서 [이동] 으로 보낸다)
    } else {
      draft_sent_.start();
    }
    set_tool("");
  });
}

// 작업 스레드에서 보내고, 받아들여졌으면 done 을, 아니면 까닭을 보인다. 그 사이 다른 로봇을 보거나 · 취소하거나 · 새 목표를 보냈으면 둘 다 하지 않는다
template <class Goal>
void NavigationPlugin::send(const Goal& goal, bool preview, std::function<void()> done) {
  run_in_background(this, [actions = actions_, goal, preview, stops = actions_->stops.load()] { actions->go(goal, preview, stops); return true; },
                    [this, done = std::move(done), turn = ++sent_, robot = host_->model().focus_robot()](std::optional<bool> ok, const std::string& error) {
    if (!active_ || turn != sent_ || robot != host_->model().focus_robot()) return;
    if (ok) done();
    else status_->setText(QString::fromStdString(error));
  });
}

void NavigationPlugin::cancel_navigation(bool tell) {
  ++actions_->stops, ++sent_;
  struct Answers {
    std::size_t waiting = 0;
    bool canceled = false;
    QString error;
  };
  const auto filters = host_->model().target_filters();
  const auto answers = std::make_shared<Answers>(Answers{filters.size(), false, {}});
  for (const auto& to : filters) {  // 로봇마다 따로: 답 없는 로봇이 나머지를 세우는 것을 늦추지 않는다
    run_in_background(this, [actions = actions_, to] { return actions->cancel(to); }, [this, tell, answers, to, turn = sent_, said = last_goal_status_](std::optional<bool> canceled, const std::string& error) {
      --answers->waiting;
      if (!canceled) answers->error += (answers->error.isEmpty() ? "" : " · ") + QString::fromStdString(srf_engine::net::to_string(to) + " " + error);
      answers->canceled = answers->canceled || canceled.value_or(false);
      if (!active_ || turn != sent_) return;
      if (!answers->error.isEmpty()) status_->setText(answers->error);
      else if (!tell || said != last_goal_status_) return;  // goal_status 가 답보다 먼저 왔다: 그것이 더 말한다
      else if (answers->canceled) srf_viz::qt::say(status_, "srf-nav.navigation.cancel_requested");
      else if (answers->waiting == 0) srf_viz::qt::say(status_, "srf-nav.navigation.there_is_no_goal_to");
    });
  }
}

void NavigationPlugin::send_goal(double x, double y, double yaw, bool preview, double z, std::function<void()> sent) {
  if (slam_status_text() != "localization") {
    srf_viz::qt::say(status_, "srf-nav.navigation.load_a_map_first_localization_2");
    return;
  }
  srf_engine::msgs::PoseStamped message;
  message.header = srf_engine::msgs::Header{host_->model().node().now(), "map"};
  message.pose.position = {x, y, z};
  message.pose.orientation = srf_engine::math::from_yaw(yaw);
  send(message, preview, [this, x, y, z, yaw, preview, sent = std::move(sent)] {
    host_->scene().set_goal(SceneView::GoalMarker{x, y, z, yaw, false});  // 도착 표식 (방향 포함) — 2D · 3D
    host_->map_view().set_goal(std::tuple<double, double, double>{x, y, yaw});
    status_->setText(reference_only(*host_, (preview ? QObject::tr("srf-nav.navigation.preview") : QObject::tr("srf-nav.navigation.going_to")).arg(x, 0, 'f', 2).arg(y, 0, 'f', 2)));
    if (sent) sent();
  });
}

void NavigationPlugin::publish_multi(bool preview) {
  follow_app();
  if (multi_goals_.empty()) {
    srf_viz::qt::say(status_, "srf-nav.navigation.no_waypoints_click_the_map");
    return;
  }
  if (slam_status_text() != "localization") {  // web 과 같다: 미리보기도 막는다
    srf_viz::qt::say(status_, "srf-nav.navigation.load_a_map_first_localization_2");
    return;
  }
  if (host_->model().fixed_frame() != "map") {
    srf_viz::qt::say(status_, "srf-nav.navigation.set_the_fixed_frame_to");
    return;
  }
  std::vector<srf_engine::msgs::PoseStamped> goals;
  goals.reserve(multi_goals_.size());
  for (const auto& [x, y, yaw] : multi_goals_) {
    srf_engine::msgs::PoseStamped pose;
    pose.header = srf_engine::msgs::Header{host_->model().node().now(), "map"};
    pose.pose.position = {x, y, 0.0};
    pose.pose.orientation = srf_engine::math::from_yaw(yaw);
    goals.push_back(std::move(pose));
  }
  send(goals, preview, [this, preview, count = goals.size()] {
    status_->setText(reference_only(*host_, preview ? QObject::tr("srf-nav.navigation.preview_of_waypoints_the_robot").arg(count)
                                                    : QObject::tr("srf-nav.navigation.started_with_waypoints").arg(count)));
  });
}

void NavigationPlugin::apply_costmap_params() {
  if (host_ == nullptr || global_inflation_ == nullptr) {
    return;
  }
  using Values = std::map<std::string, srf_engine::ParamValue>;
  const Values global{{"inflation_radius", global_inflation_->value()}, {"cost_scaling_factor", global_scaling_->value()}};
  const Values local{{"inflation_radius", local_inflation_->value()}, {"cost_scaling_factor", local_scaling_->value()}, {"width", local_width_->value()}, {"height", local_height_->value()}};
  std::string state;
  for (const auto& [node, values] : {std::pair{"global", global}, std::pair{"local", local}})
    for (const auto& [name, value] : values) state += (state.empty() ? "" : ";") + std::string(node) + "." + name + "=" + std::to_string(std::get<double>(value));
  costmap_apply_->setEnabled(false);
  run_in_background(this, [&model = host_->model(), global, local] {
    std::string error;
    const bool global_ok = model.set_parameters("global_costmap", global, error);
    const bool local_ok = model.set_parameters("local_costmap", local, error);
    if (!global_ok || !local_ok) throw std::runtime_error(error);
    return true;
  }, [this, state](std::optional<bool> ok, const std::string& error) {
    if (!active_) return;
    costmap_apply_->setEnabled(true);
    if (!ok) {
      status_->setText(QObject::tr("srf-nav.navigation.costmap_not_changed").arg(QString::fromStdString(error)));
      return;
    }
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      costmap_state_ = state;
      costmap_dirty_ = true;
    }
    refresh_costmap_state();
    srf_viz::qt::say(status_, "srf-nav.navigation.costmap_changed");
  });
}

void NavigationPlugin::refresh_costmap_state() {
  if (costmap_label_ == nullptr) {
    return;
  }
  std::string text;
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    if (!costmap_dirty_) {
      return;
    }
    costmap_dirty_ = false;
    text = costmap_state_;
  }
  std::map<std::string, std::string> values;
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ';')) {
    const auto equal = item.find('=');
    if (equal != std::string::npos) {
      values[item.substr(0, equal)] = item.substr(equal + 1);
    }
  }
  const auto set_spin = [&](QDoubleSpinBox* spin, const std::string& key) {
    const auto found = values.find(key);
    if (found != values.end() && spin != nullptr && !spin->hasFocus()) {
      try {
        spin->setValue(std::stod(found->second));
      } catch (const std::exception&) {
      }
    }
  };
  set_spin(global_inflation_, "global.inflation_radius");
  set_spin(global_scaling_, "global.cost_scaling_factor");
  set_spin(local_inflation_, "local.inflation_radius");
  set_spin(local_scaling_, "local.cost_scaling_factor");
  set_spin(local_width_, "local.width");
  set_spin(local_height_, "local.height");
  costmap_label_->setText(QString("g %1 m / %2 · l %3 m / %4")
                              .arg(QString::fromStdString(values["global.inflation_radius"]))
                              .arg(QString::fromStdString(values["global.cost_scaling_factor"]))
                              .arg(QString::fromStdString(values["local.inflation_radius"]))
                              .arg(QString::fromStdString(values["local.cost_scaling_factor"])) +
                          QString(" / %1x%2 m")
                              .arg(QString::fromStdString(values["local.width"]))
                              .arg(QString::fromStdString(values["local.height"])));
}

}  // namespace srf_nav::viz
