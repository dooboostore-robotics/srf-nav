#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <optional>
#include <stdexcept>

#include "srf_engine/action.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/planners/global_planner.hpp"
#include "srf_nav/planners/planner_plugins.hpp"

namespace srf_nav {

// nav2 planner_server 흉내: compute_path_to_pose 액션을 받아 NavPlannerPlugin 플러그인으로 계획하고
// plan(nav_msgs/Path)을 latch로 낸다. costmap은 별도 CostmapNode 노드에서 읽는다.
class PlannerServerNode final : public srf_engine::Node {
 public:
  explicit PlannerServerNode(srf_engine::Context& context, CostmapNode& global_costmap,
                         std::string name = "planner_server",
                         std::map<std::string, srf_engine::ParamValue> parameters = {},
                         PlannerRegistry registry = builtin_planners());
  ~PlannerServerNode() override;

  PlannerServerNode(const PlannerServerNode&) = delete;
  PlannerServerNode& operator=(const PlannerServerNode&) = delete;

  [[nodiscard]] srf_nav::ComputePathToPoseResult compute_path(
      const srf_nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] srf_nav::ComputePathThroughPosesResult compute_path_through_poses(
      const srf_nav::ComputePathThroughPosesGoal& goal);
  // nav2 is_path_valid 서비스. 지도 · 로봇 위치를 모르면 된다고 답한다 (nav2 와 같이)
  [[nodiscard]] srf_nav::IsPathValidResponse is_path_valid(const srf_nav::IsPathValidRequest& request) const;
  [[nodiscard]] std::vector<std::string> planner_ids() const;

 private:
  void load_plugin(const std::string& id, const std::string& type);
  std::string set_plugin(const std::string& wanted);  // 오류 글 ("" = 됐다)
  [[nodiscard]] NavPlannerPlugin* find_plugin(const std::string& id) const;  // "" = 지금 것. 없으면 nullptr
  [[nodiscard]] srf_nav::ComputePathToPoseResult plan_path(
      const srf_nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] std::optional<Pose2> pose_in_frame(const srf_engine::msgs::PoseStamped& pose, const std::string& frame) const;

  CostmapNode& costmap_;
  PlannerRegistry registry_;
  std::map<std::string, std::unique_ptr<NavPlannerPlugin>> planners_;  // 늘기만 한다: 찾아 둔 포인터는 살아 있다
  std::string current_;  // planner_id 를 비운 목표가 쓰는 것 (set_plugin)
  mutable std::mutex plugins_mutex_;  // planners_ · current_
  std::mutex planning_;  // 액션 둘은 스레드가 따로다: 플러그인에는 하나씩 (nav2 도 두 콜백을 dynamic_params_lock_ 하나로 잠근다)
  srf_engine::Parameter<std::vector<std::string>> planner_plugins_;
  srf_engine::Parameter<std::string> plan_topic_;
  srf_engine::Parameter<bool> plan_3d_;  // false: 높이 층 costmap 이어도 2D 로 찾는다 (바퀴 로봇 — 3D 탐색은 높이 층에 없는 2D 지도의 벽을 모른다)
  srf_engine::Parameter<bool> keep_altitude_;  // 2D 목표를 받는 드론: 목표 높이 대신 로봇의 지금 높이를 지킨다
  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback,
                               srf_nav::ComputePathToPoseResult>>
      action_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::ComputePathThroughPosesGoal,
                               srf_nav::ComputePathThroughPosesFeedback,
                               srf_nav::ComputePathThroughPosesResult>>
      through_action_;
};

}  // namespace srf_nav
