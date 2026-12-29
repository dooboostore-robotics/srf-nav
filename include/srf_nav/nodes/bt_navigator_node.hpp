#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_nav {

// nav2 bt_navigator 흉내: navigate_to_pose / navigate_through_poses 액션을 받아
// planner_server로 계획하고 controller_server로 따라가게 한다. 두 액션 모두 nav2 표준 인터페이스다.
// nav2 기본 BT(navigate_to_pose_w_replanning_and_recovery)의 흐름을 코드로 고정했다:
// replanning_period마다 다시 계획해 새 경로를 보내고, controller가 실패하면 number_of_recoveries번까지
// behavior_server(spin → backup → wait)로 회복한 뒤 다시 계획한다. 새 goal이 오면 지금 goal은 물러난다.
class BtNavigatorNode final : public srf_engine::Node {
 public:
  explicit BtNavigatorNode(srf_engine::Context& context, std::string name = "bt_navigator",
                       std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~BtNavigatorNode() override;

  BtNavigatorNode(const BtNavigatorNode&) = delete;
  BtNavigatorNode& operator=(const BtNavigatorNode&) = delete;

 private:
  using NavigateHandle = srf_engine::ServerGoalHandle<srf_nav::NavigateToPoseGoal,
                                          srf_nav::NavigateToPoseFeedback>;
  using ThroughHandle = srf_engine::ServerGoalHandle<srf_nav::NavigateThroughPosesGoal,
                                         srf_nav::NavigateThroughPosesFeedback>;
  using PlannerClient =
      srf_engine::ActionClient<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback,
                   srf_nav::ComputePathToPoseResult>;
  using ControllerClient = srf_engine::ActionClient<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback,
                                        srf_nav::FollowPathResult>;
  using SpinClient =
      srf_engine::ActionClient<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>;
  using BackUpClient =
      srf_engine::ActionClient<srf_nav::BackUpGoal, srf_nav::BackUpFeedback, srf_nav::BackUpResult>;
  using WaitClient =
      srf_engine::ActionClient<srf_nav::WaitGoal, srf_nav::WaitFeedback, srf_nav::WaitResult>;
  using FollowHandle = srf_engine::ClientGoalHandle<srf_nav::FollowPathGoal,
                                        srf_nav::FollowPathFeedback,
                                        srf_nav::FollowPathResult>;

  [[nodiscard]] srf_nav::ComputePathToPoseResult plan_segment(const srf_engine::msgs::PoseStamped& start,
                                                                 const srf_engine::msgs::PoseStamped& goal);
  [[nodiscard]] srf_nav::ComputePathToPoseResult plan_goal(const srf_engine::msgs::PoseStamped& goal);
  [[nodiscard]] std::optional<srf_engine::msgs::Path> plan_through(const std::vector<srf_engine::msgs::PoseStamped>& goals);
  [[nodiscard]] bool path_valid(const srf_engine::msgs::Path& path, const std::vector<srf_engine::msgs::PoseStamped>& goals);  // nav2 BT 의 IsPathValid (planner_server 의 서비스)
  [[nodiscard]] srf_nav::NavigateToPoseResult execute(NavigateHandle& handle);
  [[nodiscard]] srf_nav::NavigateThroughPosesResult execute_through(ThroughHandle& handle);
  void recover();
  void publish_status(const std::string& text);
  void publish_empty_plan();
  [[nodiscard]] std::optional<srf_engine::msgs::PoseStamped> robot_pose() const;
  [[nodiscard]] srf_nav::NavigateToPoseFeedback feedback(const srf_engine::msgs::PoseStamped& goal,
                                                            double began,
                                                            int recoveries) const;
  [[nodiscard]] srf_nav::NavigateThroughPosesFeedback through_feedback(
      const srf_engine::msgs::PoseStamped& goal, double began, int recoveries, std::uint32_t waypoint,
      const srf_engine::msgs::PoseStamped& current,
      const std::optional<srf_engine::msgs::PoseStamped>& robot) const;
  [[nodiscard]] std::shared_ptr<FollowHandle> current_follow() const;
  void set_follow(std::shared_ptr<FollowHandle> follow);
  [[nodiscard]] bool replaced();  // 이 목표 뒤에 새 목표가 와 있다

  srf_engine::Parameter<double> replanning_period_;
  srf_engine::Parameter<bool> replan_through_poses_;  // navigate_through_poses 도 경로가 막히면 다시 계획한다
  srf_engine::Parameter<std::int64_t> number_of_recoveries_;
  srf_engine::Parameter<bool> recovery_backup_;
  srf_engine::Parameter<std::string> global_frame_;
  srf_engine::Parameter<std::string> robot_base_frame_;
  srf_engine::Parameter<std::string> status_topic_;

  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  std::unique_ptr<PlannerClient> planner_;
  std::unique_ptr<ControllerClient> controller_;
  std::unique_ptr<SpinClient> spin_;
  std::unique_ptr<BackUpClient> backup_;
  std::unique_ptr<WaitClient> wait_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                               srf_nav::NavigateToPoseResult>>
      action_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::NavigateThroughPosesGoal,
                               srf_nav::NavigateThroughPosesFeedback,
                               srf_nav::NavigateThroughPosesResult>>
      through_action_;

  std::atomic<bool> preempt_{false};
  std::atomic<int> waiting_{0};  // execute_mutex_ 를 기다리는 목표 수
  std::atomic<bool> cancel_requested_{false};
  // navigate_to_pose와 navigate_through_poses는 BT 하나를 공유한다. 동시에 실행되지 않게 직렬화한다.
  std::mutex execute_mutex_;
  mutable std::mutex follow_mutex_;
  std::shared_ptr<FollowHandle> follow_handle_;
  mutable std::mutex status_mutex_;
  std::string last_status_;
};

}  // namespace srf_nav
