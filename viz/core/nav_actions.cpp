#include "core/nav_actions.hpp"

#include <stdexcept>
#include <string>

#include "srf_nav/codecs.hpp"
#include "srf_viz/core/i18n.hpp"

namespace srf_nav::viz {

namespace {
constexpr double kPlanTimeoutSec = 10.0;

template <class R, class Handle>
R planned(const std::shared_ptr<Handle>& handle) {
  if (!handle->accepted()) throw std::runtime_error(srf_viz::tr("srf-nav.nav_actions.the_planner_did_not_accept"));
  const auto result = handle->result(kPlanTimeoutSec);
  if (result.status == srf_engine::GoalStatus::Accepted) {
    (void)handle->cancel();
    throw std::runtime_error(srf_viz::tr("srf-nav.nav_actions.the_planner_did_not_answer"));
  }
  const R* r = std::any_cast<R>(&result.result);
  if (result.status != srf_engine::GoalStatus::Succeeded || r == nullptr) {
    throw std::runtime_error(r != nullptr && !r->error_msg.empty() ? r->error_msg : std::string(srf_viz::tr("srf-nav.nav_actions.no_path_found")));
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
  if (!to_pose_.send_goal(NavigateToPoseGoal{goal, {}}, {}, to)->accepted()) throw std::runtime_error(srf_viz::tr("srf-nav.nav_actions.navigate_to_pose_did_not"));
}

void NavActions::go_through(const std::vector<srf_engine::msgs::PoseStamped>& goals, const srf_engine::net::AppFilter& to) {
  if (!through_.send_goal(NavigateThroughPosesGoal{goals, {}}, {}, to)->accepted()) throw std::runtime_error(srf_viz::tr("srf-nav.nav_actions.navigate_through_poses_did_not"));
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
      try {
        plan_through_.send_goal(ComputePathThroughPosesGoal{}, {}, to);  // 목표 0 개 = 미리보기 경로도 지운다
      } catch (const std::exception&) {  // planner_server 가 없는 App: 지울 경로도 없다
      }
    } catch (const std::exception& error) {
      failed += (failed.empty() ? "" : " · ") + srf_engine::net::to_string(to) + " " + srf_engine::i18n::local_message(error);
    }
  }
  if (!failed.empty()) throw std::runtime_error(srf_viz::i18n::text("srf-nav.nav_actions.could_not_send_the_cancel", failed.c_str()));
  return canceled;
}

}  // namespace srf_nav::viz
