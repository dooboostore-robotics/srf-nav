#pragma once

#include "srf_nav/planners/global_planner.hpp"

namespace srf_nav {

class SmacPlanner2D final : public NavPlannerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  std::vector<std::pair<double, double>> create_plan(const Costmap& costmap, const Pose2& start,
                                                     const Pose2& goal) override;
  // costmap 에 높이 층이 있으면 같은 탐색을 3D (26 이웃) 로, 없으면 2D 경로 + 높이 잇기
  std::vector<srf_engine::msgs::Point> create_plan_3d(const Costmap& costmap, const Pose2& start, const Pose2& goal) override;
  [[nodiscard]] std::string type() const override { return "nav2_smac_planner::SmacPlanner2D"; }
  [[nodiscard]] std::string description() const override { return srf_engine::i18n::english("srf-nav.smac_planner_2d.smac_2d_a_on_the"); }
  [[nodiscard]] int expanded() const { return expanded_; }

 private:
  std::vector<std::pair<double, double>> smooth(const Costmap& costmap,
                                                const std::vector<std::pair<double, double>>& points) const;
  srf_engine::Parameter<double> tolerance_;
  srf_engine::Parameter<bool> allow_unknown_;
  srf_engine::Parameter<double> cost_travel_multiplier_;
  srf_engine::Parameter<std::int64_t> max_iterations_;
  srf_engine::Parameter<bool> smooth_path_;
  srf_engine::Parameter<double> w_smooth_;
  srf_engine::Parameter<double> w_data_;
  srf_engine::Parameter<std::int64_t> smoother_iterations_;
  int expanded_ = 0;
};

}  // namespace srf_nav
