#pragma once
// nav2 액션 출구 (Adapter): navigate_to_pose · navigate_through_poses · compute_path_* 를 정한 로봇에게.
// 모두 막히는 호출이라 작업 스레드 (Bus::run) 에서만 부른다. 주행 목표는 받았는지까지만 보고, 결과는 goal_status 토픽이 알린다.
#include <memory>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_nav/msgs.hpp"

namespace srf_nav::viz {

class NavActions {
 public:
  explicit NavActions(srf_engine::Context& context);
  ~NavActions();
  NavActions(const NavActions&) = delete;
  NavActions& operator=(const NavActions&) = delete;

  // 받지 않으면 던진다 (std::runtime_error · ServiceNotFoundError)
  void go(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to);
  void go_through(const std::vector<srf_engine::msgs::PoseStamped>& goals, const srf_engine::net::AppFilter& to);
  // 경로만 (움직이지 않는다). 실패하면 이유와 함께 던진다
  [[nodiscard]] srf_engine::msgs::Path plan(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to);
  [[nodiscard]] srf_engine::msgs::Path plan_through(const std::vector<srf_engine::msgs::PoseStamped>& goals,
                                                     const srf_engine::net::AppFilter& to);
  // 대상마다 그 로봇의 주행을 모두 멈춘다 (누가 보냈든). 멈춘 것이 있으면 true, 못 보낸 로봇이 있으면 나머지를 멈춘 뒤 던진다
  bool cancel(const std::vector<srf_engine::net::AppFilter>& targets);

 private:
  using ToPose = srf_engine::ActionClient<NavigateToPoseGoal, NavigateToPoseFeedback, NavigateToPoseResult>;
  using Through = srf_engine::ActionClient<NavigateThroughPosesGoal, NavigateThroughPosesFeedback, NavigateThroughPosesResult>;
  using PlanToPose = srf_engine::ActionClient<ComputePathToPoseGoal, ComputePathToPoseFeedback, ComputePathToPoseResult>;
  using PlanThrough =
      srf_engine::ActionClient<ComputePathThroughPosesGoal, ComputePathThroughPosesFeedback, ComputePathThroughPosesResult>;

  ToPose to_pose_;
  Through through_;
  PlanToPose plan_to_pose_;
  PlanThrough plan_through_;
};

}  // namespace srf_nav::viz
