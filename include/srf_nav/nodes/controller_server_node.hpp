#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/time/timer.hpp"

#include "srf_nav/controllers/controller.hpp"
#include "srf_nav/nodes/costmap_node.hpp"

namespace srf_nav {

// nav2 controller_server 흉내: follow_path 액션으로 경로를 받아 controller_frequency마다 cmd_vel을 낸다.
// local_costmap(CostmapNode)은 별도 노드에서 받는다. 경로가 새로 오면 진행 중인 goal은 물러난다.
// 3D (드론): 경로 자세의 z 를 들고 다니고, max_vel_z > 0 이면 altitude_lookahead_dist 앞 경로 점의 높이로 linear.z = altitude_gain * 높이 차
//   (±max_vel_z) 를 낸다. 높이 차가 general_goal_checker.z_goal_tolerance 보다 크면 앞으로는 가지 않고 먼저 오르내린다 (그 높이에서 앞이 막혀 있을 수 있다).
//   목표 도착은 xy · yaw 에 더해 높이도 본다. 플러그인이 내는 linear_y (holonomic) 는 cmd_vel linear.y 로 그대로 나간다.
class ControllerServerNode final : public srf_engine::Node {
 public:
  explicit ControllerServerNode(srf_engine::Context& context, CostmapNode& local_costmap,
                            std::string name = "controller_server",
                            std::map<std::string, srf_engine::ParamValue> parameters = {},
                            ControllerRegistry registry = builtin_controllers());
  ~ControllerServerNode() override;

  ControllerServerNode(const ControllerServerNode&) = delete;
  ControllerServerNode& operator=(const ControllerServerNode&) = delete;

  [[nodiscard]] srf_nav::FollowPathResult follow_path(const srf_nav::FollowPathGoal& goal);

 private:
  void load_plugin(const std::string& id, const std::string& type);
  std::string set_plugin(const std::string& wanted);  // 오류 글 ("" = 됐다)
  [[nodiscard]] NavControllerPlugin* find_plugin(const std::string& id) const;  // "" = 지금 것. 없으면 nullptr
  struct ProgressChecker {
    // 서비스로 바꾸면 바로 (check 마다 읽는다)
    srf_engine::Parameter<double> required_movement_radius;
    srf_engine::Parameter<double> movement_time_allowance;
    srf_engine::Parameter<double> required_angle;
    std::optional<std::pair<Pose2, double>> baseline;

    void reset() { baseline.reset(); }
    [[nodiscard]] bool check(const Pose2& pose, double now);
  };

  [[nodiscard]] srf_nav::FollowPathResult run(
      const srf_nav::FollowPathGoal& goal,
      srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle);
  void on_tick();
  void on_odom(const srf_engine::msgs::Odometry& odom);
  void stop();
  void publish_command(Velocity command, const std::vector<Pose2>& local_plan,
                       double distance, const std::string& frame,
                       srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle,
                       std::int64_t tick);
  [[nodiscard]] std::vector<Pose2> transform_path(const std::vector<Pose2>& path,
                                                  const std::string& source,
                                                  const std::string& target) const;
  [[nodiscard]] srf_nav::FollowPathResult fail(int code, const std::string& message);

  CostmapNode& costmap_;
  ControllerRegistry registry_;
  std::map<std::string, std::unique_ptr<NavControllerPlugin>> controllers_;  // 늘기만 한다: 찾아 둔 포인터는 살아 있다
  std::string current_;  // controller_id 를 비운 목표가 쓰는 것 (set_plugin)
  mutable std::mutex plugins_mutex_;  // controllers_ · current_
  srf_engine::Parameter<std::vector<std::string>> controller_plugins_;
  srf_engine::Parameter<double> controller_frequency_;
  srf_engine::Parameter<std::string> odom_topic_;
  srf_engine::Parameter<std::string> cmd_vel_topic_;
  srf_engine::Parameter<std::string> local_plan_topic_;
  srf_engine::Parameter<double> final_rotation_gain_;
  srf_engine::Parameter<double> final_rotation_speed_;
  srf_engine::Parameter<double> max_linear_accel_;
  srf_engine::Parameter<double> max_angular_accel_;
  srf_engine::Parameter<double> xy_goal_tolerance_;
  srf_engine::Parameter<double> yaw_goal_tolerance_;
  srf_engine::Parameter<double> startup_wait_;
  srf_engine::Parameter<double> failure_tolerance_;
  double last_valid_cmd_time_ = 0.0;
  // 고도 (드론): max_vel_z > 0 이면 경로 높이를 linear.z 로 따라간다. 0 (기본) = 지상 로봇, 높이를 보지 않는다
  srf_engine::Parameter<double> max_vel_z_;
  srf_engine::Parameter<double> altitude_gain_;
  srf_engine::Parameter<double> altitude_lookahead_dist_;
  srf_engine::Parameter<double> z_goal_tolerance_;

  ProgressChecker progress_checker_;
  mutable std::mutex velocity_mutex_;
  Velocity velocity_;
  Velocity last_command_;
  std::atomic<bool> preempt_{false};
  std::mutex tick_mutex_;
  std::condition_variable tick_cv_;
  std::uint64_t tick_seq_ = 0;
  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_subscription_;
  srf_engine::Subscription<srf_nav::SpeedLimit> speed_limit_subscription_;
  std::atomic<double> speed_limit_{0.0};
  std::atomic<bool> speed_limit_percentage_{false};
  srf_engine::Timer tick_timer_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback,
                               srf_nav::FollowPathResult>>
      action_;
  std::optional<Pose2> xy_reached_;  // 위치에 닿은 목표 (경로 좌표계): 같은 목표면 끝 방향을 맞추는 동안 위치를 다시 따지지 않는다 (nav2 stateful)
  bool path_update_ = false;  // 지난 경로가 새 경로로 바뀌며 끝났다 → 다음 시작은 같은 목표의 경로 갱신
};

}  // namespace srf_nav
