#pragma once

#include "srf_nav/planners/global_planner.hpp"

namespace srf_nav {

class SmacPlannerHybrid final : public NavPlannerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  std::vector<std::pair<double, double>> create_plan(const Costmap& costmap, const Pose2& start,
                                                     const Pose2& goal) override;
  [[nodiscard]] std::string type() const override { return "nav2_smac_planner::SmacPlannerHybrid"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::english("srf-nav.smac_planner_hybrid.smac_hybrid_a_keeps_to"); }
  [[nodiscard]] int expanded() const { return expanded_; }

 private:
  srf_engine::Parameter<std::string> motion_model_;
  srf_engine::Parameter<double> minimum_turning_radius_;
  srf_engine::Parameter<std::int64_t> angle_bins_;
  srf_engine::Parameter<double> cost_penalty_;
  srf_engine::Parameter<double> non_straight_penalty_;
  srf_engine::Parameter<double> reverse_penalty_;
  srf_engine::Parameter<double> tolerance_;
  srf_engine::Parameter<bool> allow_unknown_;
  srf_engine::Parameter<std::int64_t> max_iterations_;
  int expanded_ = 0;
};

}  // namespace srf_nav
