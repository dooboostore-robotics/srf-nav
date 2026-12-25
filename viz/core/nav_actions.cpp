#include "core/nav_actions.hpp"

#include <stdexcept>
#include <string>

#include "srf_nav/codecs.hpp"

namespace srf_nav::viz {

namespace {
constexpr double kPlanTimeoutSec = 10.0;

template <class R, class Handle>
R planned(const std::shared_ptr<Handle>& handle) {
  if (!handle->accepted()) throw std::runtime_error("플래너가 받지 않았습니다");
  const auto result = handle->result(kPlanTimeoutSec);
  if (result.status == srf_engine::GoalStatus::Accepted) {
    (void)handle->cancel();
    throw std::runtime_error("플래너가 시간 안에 답하지 않았습니다");
  }
  const R* r = std::any_cast<R>(&result.result);
  if (result.status != srf_engine::GoalStatus::Succeeded || r == nullptr) {
    throw std::runtime_error(r != nullptr && !r->error_msg.empty() ? r->error_msg : std::string("경로를 찾지 못했습니다"));
  }
  return *r;
}
}  // namespace

NavActions::NavActions(srf_engine::Context& context)
    : to_pose_(context, NAVIGATE_TO_POSE_ACTION),
      through_(context, NAVIGATE_THROUGH_POSES_ACTION),
      plan_to_pose_(context, COMPUTE_PATH_TO_POSE_ACTION),
      plan_through_(context, COMPUTE_PATH_THROUGH_POSES_ACTION) {
  register_codecs();  // 목표 · 취소가 peer 너머 로봇으로 간다
}

NavActions::~NavActions() = default;

void NavActions::go(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to) {
  if (!to_pose_.send_goal(NavigateToPoseGoal{goal, {}}, {}, to)->accepted()) throw std::runtime_error("navigate_to_pose 가 목표를 받지 않았습니다");
}

void NavActions::go_through(const std::vector<srf_engine::msgs::PoseStamped>& goals, const srf_engine::net::AppFilter& to) {
  if (!through_.send_goal(NavigateThroughPosesGoal{goals, {}}, {}, to)->accepted()) throw std::runtime_error("navigate_through_poses 가 경유점을 받지 않았습니다");
}

srf_engine::msgs::Path NavActions::plan(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to) {
  ComputePathToPoseGoal request;
  request.goal = goal;
  return planned<ComputePathToPoseResult>(plan_to_pose_.send_goal(request, {}, to)).path;
}

srf_engine::msgs::Path NavActions::plan_through(const std::vector<srf_engine::msgs::PoseStamped>& goals,
                                                const srf_engine::net::AppFilter& to) {
  ComputePathThroughPosesGoal request;
  request.goals = goals;
  return planned<ComputePathThroughPosesResult>(plan_through_.send_goal(request, {}, to)).path;
}

bool NavActions::cancel(const std::vector<srf_engine::net::AppFilter>& targets) {
  bool canceled = false;
  std::string failed;
  for (const auto& to : targets) {  // 한 로봇이 안 닿아도 나머지는 세운다
    try {
      const bool single = to_pose_.cancel_all_goals(to);
      canceled = through_.cancel_all_goals(to) || single || canceled;
    } catch (const std::exception& error) {
      failed += (failed.empty() ? "" : " · ") + srf_engine::net::to_string(to) + " " + error.what();
    }
  }
  if (!failed.empty()) throw std::runtime_error("취소를 보내지 못했습니다: " + failed);
  return canceled;
}

}  // namespace srf_nav::viz
