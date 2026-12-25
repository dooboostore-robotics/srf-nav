#pragma once

#include <random>

#include "srf_nav/controllers/controller.hpp"

namespace srf_nav {

// nav2_mppi_controller::MPPIController 흉내: 지난 제어 시퀀스에 잡음을 섞은 후보를 굴려 critic 비용을 매기고,
// exp(-비용/temperature) 가중 평균 시퀀스의 첫 명령을 낸다.
class MPPIController final : public NavControllerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  Velocity compute_velocity_commands(const Pose2& pose, const Velocity& velocity,
                                     const std::vector<Pose2>& path, const Costmap& costmap,
                                     double dt) override;
  [[nodiscard]] std::string type() const override { return "nav2_mppi_controller::MPPIController"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::english("srf-nav.mppi_controller.mppi_optimizes_sampled_trajectories_model"); }

 private:
  double score(const std::vector<Pose2>& trajectory, const std::vector<Velocity>& controls,
               const Costmap& costmap, const std::vector<Pose2>& local, const Pose2& goal,
               double to_goal, const Pose2& follow, const Pose2& ahead, const Pose2& pose,
               double model_dt) const;

  srf_engine::Parameter<std::int64_t> batch_size_;
  srf_engine::Parameter<std::int64_t> time_steps_;
  srf_engine::Parameter<double> model_dt_;
  srf_engine::Parameter<double> vx_std_;
  srf_engine::Parameter<double> wz_std_;
  srf_engine::Parameter<double> vx_max_;
  srf_engine::Parameter<double> vx_min_;
  srf_engine::Parameter<double> wz_max_;
  srf_engine::Parameter<double> temperature_;
  srf_engine::Parameter<std::int64_t> smoothing_window_;
  srf_engine::Parameter<std::int64_t> seed_;
  srf_engine::Parameter<double> cost_critic_weight_;
  srf_engine::Parameter<double> goal_critic_weight_;
  srf_engine::Parameter<double> goal_angle_critic_weight_;
  srf_engine::Parameter<double> path_align_critic_weight_;
  srf_engine::Parameter<double> path_follow_critic_weight_;
  srf_engine::Parameter<double> path_angle_critic_weight_;
  srf_engine::Parameter<double> prefer_forward_critic_weight_;
  srf_engine::Parameter<double> goal_threshold_;
  srf_engine::Parameter<double> goal_angle_threshold_;
  srf_engine::Parameter<double> path_follow_threshold_;
  srf_engine::Parameter<std::int64_t> path_follow_offset_;
  srf_engine::Parameter<std::int64_t> path_angle_offset_;
  srf_engine::Parameter<double> max_angle_to_furthest_;
  // nav2 MPPI 와 같은 이름: motion_model "DiffDrive" (기본) | "Omni" (옆 속도 vy 도 잡음을 섞어 고른다 — 드론 · 메카넘)
  srf_engine::Parameter<std::string> motion_model_;
  srf_engine::Parameter<double> vy_std_;
  srf_engine::Parameter<double> vy_max_;
  std::mt19937 rng_;
  std::vector<Velocity> control_;
};

}  // namespace srf_nav
