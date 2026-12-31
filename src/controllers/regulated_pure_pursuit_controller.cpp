#include "srf_nav/controllers/regulated_pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include "srf_engine/util/i18n/text.hpp"

namespace srf_nav {

void RegulatedPurePursuitController::configure(srf_engine::Node& node, const std::string& name) {
  NavControllerPlugin::configure(node, name);
  const auto positive = [](double value) { return value > 0.0; };
  desired_linear_vel_ = node.declare_parameter<double>(name + ".desired_linear_vel", 0.22, positive);
  lookahead_dist_ = node.declare_parameter<double>(name + ".lookahead_dist", 0.6, positive);
  min_lookahead_dist_ = node.declare_parameter<double>(name + ".min_lookahead_dist", 0.3, positive);
  max_lookahead_dist_ = node.declare_parameter<double>(name + ".max_lookahead_dist", 0.9, positive);
  lookahead_time_ = node.declare_parameter<double>(name + ".lookahead_time", 1.5, positive);
  use_velocity_scaled_lookahead_dist_ =
      node.declare_parameter<bool>(name + ".use_velocity_scaled_lookahead_dist", false);
  use_rotate_to_heading_ = node.declare_parameter<bool>(name + ".use_rotate_to_heading", true);
  allow_reversing_ = node.declare_parameter<bool>(name + ".allow_reversing", false);
  if (allow_reversing_.value() && use_rotate_to_heading_.value())  // nav2: "Disabling reversing. Both use_rotate_to_heading and allow_reversing cannot be true"
    node.logger().warn("%s: use_rotate_to_heading and allow_reversing cannot both be on, reversing is off (as in nav2)", name.c_str());
  rotate_to_heading_angular_vel_ =
      node.declare_parameter<double>(name + ".rotate_to_heading_angular_vel", 1.8, positive);
  rotate_to_heading_min_angle_ =
      node.declare_parameter<double>(name + ".rotate_to_heading_min_angle", 0.785, positive);
  max_angular_accel_ = node.declare_parameter<double>(name + ".max_angular_accel", 3.2, positive);
  use_regulated_linear_velocity_scaling_ =
      node.declare_parameter<bool>(name + ".use_regulated_linear_velocity_scaling", true);
  regulated_linear_scaling_min_radius_ =
      node.declare_parameter<double>(name + ".regulated_linear_scaling_min_radius", 0.9, positive);
  regulated_linear_scaling_min_speed_ =
      node.declare_parameter<double>(name + ".regulated_linear_scaling_min_speed", 0.05, positive);
  approach_velocity_scaling_dist_ =
      node.declare_parameter<double>(name + ".approach_velocity_scaling_dist", 0.6, positive);
  min_approach_linear_velocity_ =
      node.declare_parameter<double>(name + ".min_approach_linear_velocity", 0.05, positive);
  use_collision_detection_ = node.declare_parameter<bool>(name + ".use_collision_detection", true);
  max_allowed_time_to_collision_up_to_carrot_ = node.declare_parameter<double>(
      name + ".max_allowed_time_to_collision_up_to_carrot", 1.0, positive);
  goal_dist_tol_ = node.declare_parameter<double>(name + ".goal_dist_tol", 0.2, positive);
}

double RegulatedPurePursuitController::rotate(double angle, double current, double dt) const {
  const double target = std::copysign(
      std::min(rotate_to_heading_angular_vel_.value(),
               std::sqrt(2.0 * max_angular_accel_.value() * std::abs(angle))),
      angle);
  const double step = max_angular_accel_.value() * dt;
  return std::min(current + step, std::max(current - step, target));
}

Velocity RegulatedPurePursuitController::compute_velocity_commands(const Pose2& pose,
                                                                  const Velocity& velocity,
                                                                  const std::vector<Pose2>& path,
                                                                  const Costmap& costmap, double dt) {
  const std::size_t start = closest_index(pose, path);
  const Pose2 goal = path.back();
  local_plan_.clear();
  carrot_.clear();
  // 제자리 회전: footprint 가 있으면 돌아갈 yaw 마다 몸이 닿는지 본다 (nav2 isCollisionImminent 의 회전 분기).
  //   한 걸음 = 가장 먼 꼭짓점이 한 칸 움직이는 각도. 원(robot_radius)은 회전해도 같으니 보지 않는다.
  const auto turn = [&](double angle) {
    const double w = rotate(angle, velocity.angular, dt);
    if (use_collision_detection_.value() && !costmap.footprint.empty() && std::abs(w) > 1e-6) {
      const double step =
          costmap.resolution / calculate_min_and_max_distances(costmap.footprint).second / std::abs(w);
      const double seconds =  // 남은 각도까지만 (그 뒤로는 돌지 않는다)
          std::min(max_allowed_time_to_collision_up_to_carrot_.value(), std::abs(angle / w));
      local_plan_ = simulate(pose, 0.0, w, seconds, std::min(step, seconds));
      for (const auto& point : local_plan_) {
        if (in_collision(costmap, point, pose)) {
          throw ControllerError(srf_nav::FollowPathResult::NO_VALID_CONTROL, srf_engine::i18n::english("srf-nav.result.turning_hits"));
        }
      }
    }
    return Velocity{0.0, w};
  };
  double lookahead = lookahead_dist_.value();
  if (use_velocity_scaled_lookahead_dist_.value()) {
    lookahead = std::min(max_lookahead_dist_.value(),
                         std::max(min_lookahead_dist_.value(),
                                  std::abs(velocity.linear) * lookahead_time_.value()));
  }
  // 후진은 use_rotate_to_heading 이 꺼졌을 때만 (nav2 와 같다)
  const bool reversing = allow_reversing_.value() && !use_rotate_to_heading_.value();
  // 경로의 첫 꺾임 (cusp — 이웃한 두 선분의 방향이 반대) 까지만 carrot 을 고른다 (nav2 findVelocitySignChange): 앞 · 뒤가 바뀌는 곳을 넘어 보지 않는다
  std::size_t end = path.size();
  if (reversing)
    for (std::size_t index = start + 1; index + 1 < path.size(); ++index) {
      const double ax = path[index].x - path[index - 1].x, ay = path[index].y - path[index - 1].y;
      const double bx = path[index + 1].x - path[index].x, by = path[index + 1].y - path[index].y;
      if (ax * bx + ay * by < 0.0) {
        end = index + 1;
        break;
      }
    }
  std::size_t carrot_index = start;
  while (carrot_index + 1 < end && std::hypot(path[carrot_index].x - pose.x, path[carrot_index].y - pose.y) < lookahead) ++carrot_index;
  const Pose2 carrot = path[carrot_index];
  carrot_.push_back(carrot);
  const auto [cx, cy] = to_robot(pose, carrot.x, carrot.y);
  // 끝 방향 맞추기 (nav2 shouldRotateToGoalHeading, use_rotate_to_heading 일 때만): carrot 이 경로의 끝일 때만 본다 — 끝점 옆을 지나 나갔다 돌아오는 경로에서 가는 길에 멈춰 섰다
  if (use_rotate_to_heading_.value() && carrot_index + 1 == path.size() && std::hypot(cx, cy) < goal_dist_tol_.value()) {
    return turn(wrap_angle(goal.yaw - pose.yaw));
  }
  const double angle = std::atan2(cy, cx);
  if (use_rotate_to_heading_.value() && std::abs(angle) > rotate_to_heading_min_angle_.value()) {
    return turn(angle);
  }
  const double distance2 = cx * cx + cy * cy;
  const double curvature = distance2 > 1e-9 ? 2.0 * cy / distance2 : 0.0;
  double v = desired_linear_vel_.value();
  if (use_regulated_linear_velocity_scaling_.value() && std::abs(curvature) > 1e-9) {
    const double radius = 1.0 / std::abs(curvature);
    if (radius < regulated_linear_scaling_min_radius_.value()) {
      v = std::max(v * radius / regulated_linear_scaling_min_radius_.value(),
                   regulated_linear_scaling_min_speed_.value());
    }
  }
  double remaining = std::hypot(path[start].x - pose.x, path[start].y - pose.y);
  for (std::size_t index = start; index + 1 < path.size(); ++index) {
    remaining += std::hypot(path[index + 1].x - path[index].x, path[index + 1].y - path[index].y);
  }
  if (remaining < approach_velocity_scaling_dist_.value()) {
    v = std::max(v * remaining / approach_velocity_scaling_dist_.value(),
                 min_approach_linear_velocity_.value());
  }
  if (reversing && cx < 0.0) v = -v;  // carrot 이 몸 뒤: 그 원호를 후진으로 (nav2: x_vel_sign = carrot_x >= 0 ? 1 : -1)
  const double w = v * curvature;
  const double speed = std::max(std::abs(v), 1e-6);
  const double seconds = std::min(max_allowed_time_to_collision_up_to_carrot_.value(), std::sqrt(distance2) / speed);
  local_plan_ = simulate(pose, v, w, seconds, costmap.resolution / speed);
  if (use_collision_detection_.value()) {
    for (const auto& point : local_plan_) {
      if (in_collision(costmap, point, pose)) {
        throw ControllerError(srf_nav::FollowPathResult::NO_VALID_CONTROL,
                              v < 0.0 ? srf_engine::i18n::english("srf-nav.result.path_behind_hits") : srf_engine::i18n::english("srf-nav.result.path_ahead_hits"));
      }
    }
  }
  return Velocity{v, w};
}

}  // namespace srf_nav
