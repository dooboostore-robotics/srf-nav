#include "srf_nav/nodes/behavior_server_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <thread>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_nav/controllers/controller.hpp"

namespace srf_nav {

BehaviorServerNode::BehaviorServerNode(srf_engine::Context& context, std::string name,
                               std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      cmd_vel_topic_(declare_parameter<std::string>("cmd_vel_topic", "cmd_vel_nav")),
      odom_topic_(declare_parameter<std::string>("odom_topic", "odom", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      max_ang_(declare_parameter<double>("max_ang", 1.0, [](double value) { return value > 0.0; })),
      max_lin_(declare_parameter<double>("max_lin", 0.1, [](double value) { return value > 0.0; })),
      simulate_ahead_time_(declare_parameter<double>("simulate_ahead_time", 2.0,
                                                     [](double value) { return value >= 0.0; })) {
  switch_topic(cmd_vel_topic_.value(), {.parameter = "enable_cmd_vel", .warning = "a spin or a back-up when the way is blocked does not move the robot"});
  odom_subscription_ = subscribe<srf_engine::msgs::Odometry>(
      odom_topic_.value(), [this](const srf_engine::msgs::Odometry& odom) { on_odom(odom); }, srf_engine::QOS_SENSOR_DATA);
  spin_action_ = std::make_unique<
      srf_engine::ActionServer<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>>(
      context, srf_nav::SPIN_ACTION,
      [this](SpinHandle& handle) { return execute_spin(handle); });
  backup_action_ = std::make_unique<
      srf_engine::ActionServer<srf_nav::BackUpGoal, srf_nav::BackUpFeedback, srf_nav::BackUpResult>>(
      context, srf_nav::BACKUP_ACTION,
      [this](BackUpHandle& handle) { return execute_backup(handle); });
  wait_action_ = std::make_unique<
      srf_engine::ActionServer<srf_nav::WaitGoal, srf_nav::WaitFeedback, srf_nav::WaitResult>>(
      context, srf_nav::WAIT_ACTION,
      [this](WaitHandle& handle) { return execute_wait(handle); });
}

BehaviorServerNode::BehaviorServerNode(srf_engine::Context& context, CostmapNode& local_costmap, std::string name,
                               std::map<std::string, srf_engine::ParamValue> parameters)
    : BehaviorServerNode(context, std::move(name), std::move(parameters)) {
  local_costmap_ = &local_costmap;
}

BehaviorServerNode::~BehaviorServerNode() {
  shutdown();  // 구독 · 타이머 콜백이 아래에서 지우는 멤버를 더 만지지 못하게 (Node::~Node 는 멤버가 사라진 뒤에야 끊는다)
  if (spin_action_) {
    spin_action_->shutdown();
  }
  if (backup_action_) {
    backup_action_->shutdown();
  }
  if (wait_action_) {
    wait_action_->shutdown();
  }
}

void BehaviorServerNode::on_odom(const srf_engine::msgs::Odometry& odom) {
  std::lock_guard<std::mutex> lock(odom_mutex_);
  odom_x_ = odom.pose.pose.position.x;
  odom_y_ = odom.pose.pose.position.y;
  odom_yaw_ = srf_engine::math::yaw_of(odom.pose.pose.orientation);
  has_odom_ = true;
}

void BehaviorServerNode::publish_velocity(double linear, double angular) {
  srf_engine::msgs::Twist twist;
  twist.linear.x = linear;
  twist.angular.z = angular;
  publish(cmd_vel_topic_.value(), std::move(twist), srf_engine::QOS_COMMAND);
}

void BehaviorServerNode::stop() { publish_velocity(0.0, 0.0); }

// nav2 Spin / DriveOnHeading::isCollisionFree 흉내: 이 속도로 simulate_ahead_time 동안 (남은 각도·거리까지) 갈 자세마다
// footprint 테두리가 LETHAL 에 닿는지 본다. local_costmap·footprint 가 없으면 보지 않는다 (예전 그대로).
bool BehaviorServerNode::collision_ahead(double linear, double angular, double remaining) const {
  if (local_costmap_ == nullptr) {
    return false;
  }
  const auto costmap = local_costmap_->costmap();
  const auto pose = local_costmap_->get_robot_pose();
  if (!costmap || !pose || costmap->footprint.empty()) {
    return false;
  }
  const double speed = std::max(std::abs(linear), std::abs(angular));
  const double seconds = std::min(simulate_ahead_time_.value(), remaining / std::max(speed, 1e-6));
  if (!(seconds > 0.0)) {
    return false;
  }
  constexpr double kStep = 0.05;  // 회전 1 rad/s 면 0.05 rad — 가장 먼 꼭짓점(0.24 m)이 한 칸보다 덜 움직인다
  for (const auto& point :
       simulate(Pose2{pose->x, pose->y, pose->theta, local_costmap_->get_robot_z().value_or(0.0)}, linear, angular, seconds,
                std::min(kStep, seconds))) {
    if (costmap->footprint_cost(point.x, point.y, point.yaw, point.z) >= LETHAL_OBSTACLE) {  // 높이 층이 있으면 그 높이에서
      return true;
    }
  }
  return false;
}

srf_nav::SpinResult BehaviorServerNode::execute_spin(SpinHandle& handle) {
  srf_nav::SpinResult result;
  const double target = std::abs(handle.goal().target_yaw);
  const double began = now();
  const double sign = handle.goal().target_yaw >= 0.0 ? 1.0 : -1.0;
  double traveled = 0.0;
  std::optional<double> previous;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (has_odom_) {
      previous = odom_yaw_;
    }
  }
  for (;;) {
    if (handle.is_cancel_requested()) {
      stop();
      result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
      return result;
    }
    if (now() - began >= handle.goal().time_allowance) {
      stop();
      result.error_code = srf_nav::SpinResult::TIMEOUT;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.not_turned_in_time") + (": " + std::to_string(handle.goal().time_allowance)) + " s";
      return result;
    }
    if (traveled >= target) {
      stop();
      return result;
    }
    if (collision_ahead(0.0, sign * max_ang_.value(), target - traveled)) {
      stop();
      result.error_code = srf_nav::SpinResult::COLLISION_AHEAD;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.spin_hits");
      return result;
    }
    publish_velocity(0.0, sign * max_ang_.value());
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (previous && has_odom_) {
        traveled += std::abs(std::atan2(std::sin(odom_yaw_ - *previous), std::cos(odom_yaw_ - *previous)));
        previous = odom_yaw_;
      }
    }
    srf_nav::SpinFeedback feedback;
    feedback.angular_distance_traveled = traveled;
    feedback.total_elapsed_time = now() - began;
    handle.publish_feedback(feedback);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

srf_nav::BackUpResult BehaviorServerNode::execute_backup(BackUpHandle& handle) {
  srf_nav::BackUpResult result;
  const double target = std::abs(handle.goal().backup_dist);
  const double began = now();
  double traveled = 0.0;
  std::optional<std::pair<double, double>> previous;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (has_odom_) {
      previous = std::make_pair(odom_x_, odom_y_);
    }
  }
  for (;;) {
    if (handle.is_cancel_requested()) {
      stop();
      result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
      return result;
    }
    if (now() - began >= handle.goal().time_allowance) {
      stop();
      result.error_code = srf_nav::BackUpResult::TIMEOUT;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.not_backed_up_in_time") + (": " + std::to_string(handle.goal().time_allowance)) + " s";
      return result;
    }
    if (traveled >= target) {
      stop();
      return result;
    }
    if (collision_ahead(-std::abs(handle.goal().backup_speed), 0.0, target - traveled)) {
      stop();
      result.error_code = srf_nav::BackUpResult::COLLISION;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.back_up_hits");
      return result;
    }
    publish_velocity(-std::abs(handle.goal().backup_speed), 0.0);
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (previous && has_odom_) {
        traveled += std::hypot(odom_x_ - previous->first, odom_y_ - previous->second);
        previous = std::make_pair(odom_x_, odom_y_);
      }
    }
    srf_nav::BackUpFeedback feedback;
    feedback.distance_traveled = traveled;
    feedback.total_elapsed_time = now() - began;
    handle.publish_feedback(feedback);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

srf_nav::WaitResult BehaviorServerNode::execute_wait(WaitHandle& handle) {
  srf_nav::WaitResult result;
  const double began = now();
  const double duration = handle.goal().wait_duration;
  while (now() - began < duration) {
    if (handle.is_cancel_requested()) {
      stop();
      result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
      return result;
    }
    srf_nav::WaitFeedback feedback;
    feedback.time_left = std::max(0.0, duration - (now() - began));
    handle.publish_feedback(feedback);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  stop();
  return result;
}

}  // namespace srf_nav
