#pragma once

#include "srf_nav/controllers/controller.hpp"

namespace srf_nav {

// nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController 흉내:
// 경로 위 lookahead 거리의 점(carrot)으로 가는 원호의 곡률로 회전 속도를 정하고, 급커브/목표 근처에서 앞 속도를 줄인다.
// allow_reversing (nav2 와 같다): carrot 이 몸 뒤 (x < 0) 면 그 원호를 후진으로 따라간다. carrot 은 경로가 방향을 바꾸는 첫 꺾임 (cusp) 까지만 본다.
//   use_rotate_to_heading 과 같이 켤 수 없다 — 둘 다 켜면 nav2 처럼 후진을 끈다 (제자리 회전이 이긴다).
class RegulatedPurePursuitController final : public NavControllerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  Velocity compute_velocity_commands(const Pose2& pose, const Velocity& velocity,
                                     const std::vector<Pose2>& path, const Costmap& costmap,
                                     double dt) override;
  [[nodiscard]] std::string type() const override { return "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::tr_later("Regulated Pure Pursuit: follows a point ahead on the path (slower in curves and near obstacles, turns in place for large angles)"); }

  [[nodiscard]] const std::vector<Pose2>& carrot() const { return carrot_; }

 private:
  double rotate(double angle, double current, double dt) const;

  srf_engine::Parameter<double> desired_linear_vel_;
  srf_engine::Parameter<double> lookahead_dist_;
  srf_engine::Parameter<double> min_lookahead_dist_;
  srf_engine::Parameter<double> max_lookahead_dist_;
  srf_engine::Parameter<double> lookahead_time_;
  srf_engine::Parameter<bool> use_velocity_scaled_lookahead_dist_;
  srf_engine::Parameter<bool> use_rotate_to_heading_;
  srf_engine::Parameter<bool> allow_reversing_;
  srf_engine::Parameter<double> rotate_to_heading_angular_vel_;
  srf_engine::Parameter<double> rotate_to_heading_min_angle_;
  srf_engine::Parameter<double> max_angular_accel_;
  srf_engine::Parameter<bool> use_regulated_linear_velocity_scaling_;
  srf_engine::Parameter<double> regulated_linear_scaling_min_radius_;
  srf_engine::Parameter<double> regulated_linear_scaling_min_speed_;
  srf_engine::Parameter<double> approach_velocity_scaling_dist_;
  srf_engine::Parameter<double> min_approach_linear_velocity_;
  srf_engine::Parameter<bool> use_collision_detection_;
  srf_engine::Parameter<double> max_allowed_time_to_collision_up_to_carrot_;
  srf_engine::Parameter<double> goal_dist_tol_;
  std::vector<Pose2> carrot_;
};

}  // namespace srf_nav
