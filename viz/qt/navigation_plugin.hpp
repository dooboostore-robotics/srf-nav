#pragma once

#include <QObject>

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/topic.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QDoubleSpinBox;
class QComboBox;
class QLabel;
class QPushButton;
class QTimer;

namespace srf_nav::viz {

// 주행 목표 플러그인: Initialpose Estimate, 2D Goal Pose, Multi Goal, Preview/Cancel.
// 위치는 ROS 2 표준 initialpose 토픽, 주행/미리보기/취소는 nav2 표준 액션으로 보낸다 (액션 클라이언트는 이 플러그인이 갖는다).
class NavigationPlugin final : public QObject, public srf_viz::qt::VizPlugin {
  Q_OBJECT

 public:
  NavigationPlugin();
  ~NavigationPlugin() override;

  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void set_tool(const std::string& tool);
  void sync_waypoints();
  void update_buttons();
  void update_multi_label();
  void remove_last_multi_goal();
  void handle_tool_pose(double x, double y, double yaw, bool from_map);
  void publish_initial_pose(double x, double y, double yaw);
  bool send_goal(double x, double y, double yaw, bool preview, double z = 0.0);  // z 0 = 높이 없음 (플래너가 지금 고도를 지킨다)
  void send_draft();  // 3D 장면에 놓아 둔 목표 (SceneView::goal 의 draft) 를 single_preview_ 대로 보낸다
  void publish_multi(bool preview);
  void apply_costmap_params();
  void refresh_costmap_state();
  bool load_costmap_params();  // 읽었으면 true (아직 서비스가 안 보이면 false — 타이머가 다시 부른다)
  void set_plugin(const std::string& node, const std::string& plugin);
  bool load_plugins();  // planner_server · controller_server 의 고르는 칸을 서버의 목록으로
  void tick();  // 300 ms: 안내 글 · goal_status · 웨이포인트 줄 (SLAM 모드) · 못 읽은 파라미터 다시
  void update_hint();
  [[nodiscard]] std::string slam_status_text() const;

  struct Actions;  // navigate_to_pose / navigate_through_poses / compute_path_* clients
  std::unique_ptr<Actions> actions_;

  srf_viz::qt::VizHost* host_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QLabel* status_ = nullptr;
  QLabel* multi_label_ = nullptr;
  QLabel* costmap_label_ = nullptr;
  struct PluginBox {
    std::string node;
    QComboBox* box = nullptr;
    QLabel* note = nullptr;  // 지금 것의 설명
  };
  std::vector<PluginBox> plugin_boxes_;
  std::string plugins_app_;  // 목록을 읽은 App
  QLabel* hint_ = nullptr;
  QPushButton* pose_button_ = nullptr;
  QPushButton* preview_button_ = nullptr;
  QPushButton* move_button_ = nullptr;
  QPushButton* multi_button_ = nullptr;
  QPushButton* multi_preview_button_ = nullptr;
  QPushButton* multi_go_button_ = nullptr;
  QPushButton* clear_button_ = nullptr;
  QPushButton* costmap_apply_ = nullptr;
  QDoubleSpinBox* global_inflation_ = nullptr;
  QDoubleSpinBox* global_scaling_ = nullptr;
  QDoubleSpinBox* local_inflation_ = nullptr;
  QDoubleSpinBox* local_scaling_ = nullptr;
  QDoubleSpinBox* local_width_ = nullptr;
  QDoubleSpinBox* local_height_ = nullptr;
  QTimer* timer_ = nullptr;
  std::vector<std::tuple<double, double, double>> multi_goals_;
  std::string active_tool_;
  bool single_preview_ = false;
  bool active_ = false;
  bool costmap_loaded_ = false, plugins_loaded_ = false;
  std::string last_goal_status_;
  mutable std::mutex costmap_mutex_;
  std::string costmap_state_;
  bool costmap_dirty_ = false;
};

}  // namespace srf_nav::viz
