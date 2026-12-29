#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "srf_engine/action/action_server.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"

#include "srf_nav/nodes/costmap_node.hpp"

namespace srf_nav {

// nav2 behavior_server 흉내: spin(제자리 회전) · backup(후진) · wait(대기).
// cmd_vel 토픽에 직접 속도를 내고 odom으로 진행을 확인한다. bt_navigator가 controller 실패 시 부른다.
// local_costmap 을 주고 거기 footprint 가 있으면 (nav2 처럼) simulate_ahead_time 앞까지 돌/물러날 자세의 몸이
// 벽에 닿는지 보고, 닿으면 멈추고 실패한다 (spin COLLISION_AHEAD, backup COLLISION).
class BehaviorServerNode final : public srf_engine::Node {
 public:
  explicit BehaviorServerNode(srf_engine::Context& context, std::string name = "behavior_server",
                          std::map<std::string, srf_engine::ParamValue> parameters = {});
  BehaviorServerNode(srf_engine::Context& context, CostmapNode& local_costmap, std::string name = "behavior_server",
                 std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~BehaviorServerNode() override;

  BehaviorServerNode(const BehaviorServerNode&) = delete;
  BehaviorServerNode& operator=(const BehaviorServerNode&) = delete;

 private:
  using SpinHandle = srf_engine::ServerGoalHandle<srf_nav::SpinGoal, srf_nav::SpinFeedback>;
  using BackUpHandle = srf_engine::ServerGoalHandle<srf_nav::BackUpGoal, srf_nav::BackUpFeedback>;
  using WaitHandle = srf_engine::ServerGoalHandle<srf_nav::WaitGoal, srf_nav::WaitFeedback>;

  srf_nav::SpinResult execute_spin(SpinHandle& handle);
  srf_nav::BackUpResult execute_backup(BackUpHandle& handle);
  srf_nav::WaitResult execute_wait(WaitHandle& handle);
  void on_odom(const srf_engine::msgs::Odometry& odom);
  void publish_velocity(double linear, double angular);
  void stop();
  [[nodiscard]] bool collision_ahead(double linear, double angular, double remaining) const;

  srf_engine::Parameter<std::string> cmd_vel_topic_;
  srf_engine::Parameter<std::string> odom_topic_;
  srf_engine::Parameter<double> max_ang_;
  srf_engine::Parameter<double> max_lin_;
  srf_engine::Parameter<double> simulate_ahead_time_;
  CostmapNode* local_costmap_ = nullptr;

  mutable std::mutex odom_mutex_;
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_yaw_ = 0.0;
  bool has_odom_ = false;

  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_subscription_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>>
      spin_action_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::BackUpGoal, srf_nav::BackUpFeedback,
                               srf_nav::BackUpResult>>
      backup_action_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::WaitGoal, srf_nav::WaitFeedback, srf_nav::WaitResult>>
      wait_action_;
};

}  // namespace srf_nav
