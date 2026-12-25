#pragma once

#include "srf_nav/controllers/controller.hpp"

namespace srf_nav {

// dwb_core::DWBLocalPlanner 흉내 (DWA 계열): 가속 한계 안의 (v, w) 표본을 sim_time 동안 굴려 critic 점수의 합이 가장 낮은 것을 고른다.
class DWBLocalPlanner final : public NavControllerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  Velocity compute_velocity_commands(const Pose2& pose, const Velocity& velocity,
                                     const std::vector<Pose2>& path, const Costmap& costmap,
                                     double dt) override;
  [[nodiscard]] std::string type() const override { return "dwb_core::DWBLocalPlanner"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::tr_later("DWB: searches a window of velocities (Dynamic Window)"); }

 private:
  [[nodiscard]] std::vector<Pose2> pruned_path(const Pose2& pose, const std::vector<Pose2>& path) const;

  srf_engine::Parameter<double> min_vel_x_;
  srf_engine::Parameter<double> max_vel_x_;
  srf_engine::Parameter<double> max_vel_theta_;
  srf_engine::Parameter<double> acc_lim_x_;
  srf_engine::Parameter<double> acc_lim_theta_;
  srf_engine::Parameter<double> decel_lim_x_;
  srf_engine::Parameter<double> decel_lim_theta_;
  srf_engine::Parameter<std::int64_t> vx_samples_;
  srf_engine::Parameter<std::int64_t> vtheta_samples_;
  srf_engine::Parameter<double> sim_time_;
  srf_engine::Parameter<double> prune_distance_;
  srf_engine::Parameter<double> xy_goal_tolerance_;
  srf_engine::Parameter<double> rotate_to_goal_scale_;
  srf_engine::Parameter<double> base_obstacle_scale_;
  srf_engine::Parameter<double> goal_align_scale_;
  srf_engine::Parameter<double> path_align_scale_;
  srf_engine::Parameter<double> path_dist_scale_;
  srf_engine::Parameter<double> goal_dist_scale_;
  srf_engine::Parameter<double> path_align_forward_;
  srf_engine::Parameter<double> goal_align_forward_;
  // holonomic (드론 · 메카넘, nav2 DWB 와 같은 이름): max_vel_y > min_vel_y 면 옆 속도도 표본으로 고른다. 기본 0 · 0 = 차동 구동
  srf_engine::Parameter<double> min_vel_y_;
  srf_engine::Parameter<double> max_vel_y_;
  srf_engine::Parameter<double> acc_lim_y_;
  srf_engine::Parameter<double> decel_lim_y_;
  srf_engine::Parameter<std::int64_t> vy_samples_;
};

}  // namespace srf_nav
