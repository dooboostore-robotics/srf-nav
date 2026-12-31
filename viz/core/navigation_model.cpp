#include "core/navigation_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_viz/core/frames.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/map/map_layer_set.hpp"
#include "srf_viz/core/services/action_service.hpp"
#include "srf_viz/core/services/topic_service.hpp"

namespace srf_nav::viz {

using srf_viz::core::Goal;
using srf_viz::core::Pose2;
using srf_viz::core::Task;
using srf_viz::core::Unit;
namespace msgs = srf_engine::msgs;

namespace {
constexpr double kPlanTimeoutSec = 10.0;
}  // namespace

NavigationModel::NavigationModel(srf_viz::core::TopicService& topics, srf_viz::core::ActionService& actions)
    : topics_(topics),
      actions_(actions),
      slam_(topics.subscribe<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      goal_(topics.subscribe<msgs::String>("goal_status", srf_engine::QOS_LATCHED)),
      plan_(topics.subscribe<msgs::Path>("plan", srf_engine::QOS_LATCHED)),
      preview_path_("preview_path", topics.dispatcher(), topics.robots()) {
  register_codecs();  // 목표 · 취소가 peer 너머 로봇으로 간다
  actions_.open<NavigateToPoseGoal, NavigateToPoseFeedback, NavigateToPoseResult>(NAVIGATE_TO_POSE_ACTION);
  actions_.open<NavigateThroughPosesGoal, NavigateThroughPosesFeedback, NavigateThroughPosesResult>(NAVIGATE_THROUGH_POSES_ACTION);
  actions_.open<ComputePathToPoseGoal, ComputePathToPoseFeedback, ComputePathToPoseResult>(COMPUTE_PATH_TO_POSE_ACTION);
  actions_.open<ComputePathThroughPosesGoal, ComputePathThroughPosesFeedback, ComputePathThroughPosesResult>(COMPUTE_PATH_THROUGH_POSES_ACTION);
}

std::string NavigationModel::slam_status() const {
  const auto message = slam_.latest();
  return message && !message->data.empty() ? message->data : std::string("idle");
}

std::string NavigationModel::goal_status() const {
  const auto message = goal_.latest();
  return message ? message->data : std::string();
}

namespace {
double gap(srf_viz::core::Point2 a, srf_viz::core::Point2 b) { return std::hypot(a.x - b.x, a.y - b.y); }

// path[from] 부터 앞으로 reach [m] 안에서 robot 에 가장 가까운 점
std::size_t nearest(const std::vector<srf_viz::core::Point2>& path, srf_viz::core::Point2 robot, std::size_t from, double reach) {
  std::size_t best = from;
  double walked = 0.0;
  for (std::size_t i = from + 1; i < path.size() && (walked += gap(path[i - 1], path[i])) <= reach; ++i) {
    if (gap(path[i], robot) < gap(path[best], robot)) best = i;
  }
  return best;
}
}  // namespace

std::optional<NavigationModel::Trip> NavigationModel::trip(const srf_viz::core::Frames& frames) {
  static const std::set<std::string> kMoving = {"planning", "following", "recovering", "waypoint reached", "aligning waypoint"};
  constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
  constexpr double kStep = 1.0, kOff = 0.5, kSameGoal = 0.1;  // [m]
  const std::string robot = topics_.robots().focus();
  if (robot.empty() && goal_.robots().size() > 1) return std::nullopt;  // 상태 · 경로가 서로 다른 로봇 것일 수 있다
  const std::string status = goal_status();
  if (kMoving.count(status) == 0) {
    trip_ = {};
    return status == "reached" ? std::optional<Trip>({1.0, 0.0}) : std::nullopt;
  }
  const auto plan = plan_.latest();
  const auto pose = frames.pose(srf_viz::core::MapLayerOptions{}.robot_frame);
  std::vector<srf_viz::core::Point2> points;
  if (plan && pose && status != "planning") {  // planning 동안의 plan 은 앞 목표의 것이다
    for (const auto& p : plan->poses) points.push_back({p.pose.position.x, p.pose.position.y});
    points = frames.to_fixed(plan->header.frame_id, points);
  }
  if (points.empty()) {
    trip_ = {};
    return Trip{kUnknown, kUnknown};
  }
  if (robot != trip_.robot || gap(points.back(), trip_.goal) > kSameGoal) trip_ = {};  // 새 목표
  trip_.robot = robot;
  trip_.goal = points.back();
  // 갔다 돌아오는 길은 두 번 지난다: 새 경로면 전체에서, 그다음은 있던 점의 조금 앞까지만 찾는다 (오래 안 봤거나 벗어났으면 다시 전체)
  if (plan == trip_.plan) trip_.at = nearest(points, pose->point(), trip_.at, kStep);
  if (plan != trip_.plan || gap(points[trip_.at], pose->point()) > kOff) {
    trip_.at = nearest(points, pose->point(), 0, std::numeric_limits<double>::infinity());
  }
  trip_.plan = plan;
  double remaining = gap(pose->point(), points[trip_.at]);
  for (std::size_t i = trip_.at + 1; i < points.size(); ++i) remaining += gap(points[i - 1], points[i]);
  trip_.length = std::max(trip_.length, remaining);
  return Trip{trip_.length > 0.0 ? 1.0 - remaining / trip_.length : 0.0, remaining};
}

std::string NavigationModel::tally(const srf_viz::core::TopicSlot<msgs::String>& slot, const std::string& empty_as) const {
  if (!topics_.robots().focus().empty()) return {};
  const auto robots = slot.robots();
  if (robots.size() < 2) return {};
  std::map<std::string, int> counts;
  for (const auto& robot : robots) {
    const auto message = slot.latest_from(robot);
    ++counts[message && !message->data.empty() ? message->data : empty_as];
  }
  std::string out;
  for (const auto& [value, n] : counts) out += (out.empty() ? "" : " · ") + value + " " + std::to_string(n);
  return out;
}

std::string NavigationModel::slam_text() const {
  const auto many = tally(slam_, "idle");
  return many.empty() ? "SLAM " + slam_status() : srf_viz::i18n::text("srf-nav.navigation_model.slam_several_robots", many.c_str());
}

std::string NavigationModel::goal_text() const {
  if (const auto many = tally(goal_, srf_viz::tr("srf-nav.common.none")); !many.empty()) return srf_viz::i18n::text("srf-nav.navigation_model.goal_several_robots", many.c_str());
  const auto s = goal_status();
  return s.empty() ? std::string(srf_viz::tr("srf-nav.navigation_model.no_goal")) : srf_viz::i18n::text("srf-nav.navigation_model.goal", s.c_str());
}

bool NavigationModel::all_localized() const {
  if (!topics_.robots().focus().empty()) return localized();
  const auto robots = slam_.robots();
  if (robots.empty()) return false;
  for (const auto& robot : robots) {
    const auto message = slam_.latest_from(robot);
    if (!message || message->data != "localization") return false;
  }
  return true;
}

// shortcut: 지도 좌표 = "map" 으로 본다 (고정 좌표계가 map 이 아니면 틀린다) — fixed_frame 을 바꿔 쓰는 곳이 생기면 Frames 로 옮긴다
msgs::PoseStamped NavigationModel::stamped(Pose2 pose) const {
  msgs::PoseStamped out;
  out.header = msgs::Header{topics_.node().now(), "map"};
  out.pose.position.x = pose.x;
  out.pose.position.y = pose.y;
  out.pose.orientation = srf_engine::math::from_yaw(pose.yaw);
  return out;
}

Task<Unit> NavigationModel::refuse(std::string why) const {
  srf_viz::core::Promise<Unit> done(topics_.dispatcher());
  done.reject(std::move(why));
  return done.task();
}

std::optional<std::string> NavigationModel::cannot_go() const {
  if (!localized()) return srf_viz::i18n::text("srf-nav.navigation_model.the_position_is_not_known", slam_status().c_str());
  if (waiting_) return srf_viz::tr("srf-nav.navigation_model.no_answer_to_the_last");
  return std::nullopt;
}

Task<Unit> NavigationModel::when_accepted(const Task<Goal>& sent, std::string refused, std::function<void(const Goal&, const Done&)> next) {
  const auto done = std::make_shared<srf_viz::core::Promise<Unit>>(topics_.dispatcher());
  waiting_ = true;
  sent.then(lifetime_.guard(), [this, done, refused = std::move(refused), next = std::move(next)](const srf_viz::core::Result<Goal>& goal) {
    waiting_ = false;
    if (!goal) done->reject(goal.error());
    else if (!goal.value().accepted()) done->reject(refused);
    else next(goal.value(), done);
  });
  return done->task();
}

std::optional<std::string> NavigationModel::set_initial_pose(Pose2 pose) {
  if (slam_status() == "idle") return srf_viz::tr("srf-nav.navigation_model.slam_is_off_so_the");
  msgs::PoseWithCovarianceStamped message;
  const auto p = stamped(pose);
  message.header = p.header;
  message.pose.pose = p.pose;
  message.pose.covariance[0] = 0.25;   // x 0.5 m
  message.pose.covariance[7] = 0.25;   // y 0.5 m
  message.pose.covariance[35] = 0.0685;  // yaw 15°
  topics_.publish("initialpose", message, srf_engine::QOS_DEFAULT);
  return std::nullopt;
}

Task<Unit> NavigationModel::go(Pose2 goal) {
  if (const auto why = cannot_go()) return refuse(*why);
  return when_accepted(actions_.send_goal<NavigateToPoseGoal, NavigateToPoseFeedback, NavigateToPoseResult>(NAVIGATE_TO_POSE_ACTION, {stamped(goal), {}}),
                       srf_viz::tr("srf-nav.navigation_model.navigate_to_pose_did_not"), [](const Goal&, const Done& done) { done->resolve(Unit{}); });
}

Task<Unit> NavigationModel::go_waypoints() {
  if (waypoints_.empty()) return refuse(srf_viz::tr("srf-nav.common.no_waypoints"));
  if (const auto why = cannot_go()) return refuse(*why);
  std::vector<msgs::PoseStamped> goals;
  for (const auto& p : waypoints_) goals.push_back(stamped(p));
  return when_accepted(actions_.send_goal<NavigateThroughPosesGoal, NavigateThroughPosesFeedback, NavigateThroughPosesResult>(NAVIGATE_THROUGH_POSES_ACTION, {std::move(goals), {}}),
                       srf_viz::tr("srf-nav.navigation_model.navigate_through_poses_did_not"), [](const Goal&, const Done& done) { done->resolve(Unit{}); });
}

template <class GoalMsg, class Feedback, class Result>
Task<Unit> NavigationModel::plan(const char* action, GoalMsg goal) {
  if (waiting_) return refuse(srf_viz::tr("srf-nav.navigation_model.no_answer_to_the_last"));
  return when_accepted(actions_.send_goal<GoalMsg, Feedback, Result>(action, std::move(goal)), srf_viz::tr("srf-nav.navigation_model.the_planner_did_not_accept"), [this, robot = topics_.robots().focus()](const Goal& sent, const Done& done) {
    waiting_ = true;  // 경로가 올 때까지: 앞의 경로가 늦게 와 뒤의 것을 덮지 않게
    sent.result(kPlanTimeoutSec).then(lifetime_.guard(), [this, robot, sent, done](const srf_viz::core::Result<srf_engine::ActionResult>& end) {
      waiting_ = false;
      if (!end) return done->reject(end.error());
      if (end.value().status == srf_engine::GoalStatus::Accepted) {  // 아직 안 끝났다
        sent.cancel();
        return done->reject(srf_viz::tr("srf-nav.navigation_model.the_planner_did_not_answer"));
      }
      const auto* found = std::any_cast<Result>(&end.value().result);
      if (end.value().status != srf_engine::GoalStatus::Succeeded || found == nullptr) {
        return done->reject(found != nullptr && !found->error_msg.empty() ? srf_viz::i18n::received(found->error_msg) : std::string(srf_viz::tr("srf-nav.navigation_model.no_path_found")));
      }
      preview_path_.accept(robot, found->path);
      done->resolve(Unit{});
    });
  });
}

Task<Unit> NavigationModel::preview(Pose2 goal) {
  ComputePathToPoseGoal request;
  request.goal = stamped(goal);
  return plan<ComputePathToPoseGoal, ComputePathToPoseFeedback, ComputePathToPoseResult>(COMPUTE_PATH_TO_POSE_ACTION, std::move(request));
}

Task<Unit> NavigationModel::preview_waypoints() {
  if (waypoints_.empty()) return refuse(srf_viz::tr("srf-nav.common.no_waypoints"));
  ComputePathThroughPosesGoal request;
  for (const auto& p : waypoints_) request.goals.push_back(stamped(p));
  return plan<ComputePathThroughPosesGoal, ComputePathThroughPosesFeedback, ComputePathThroughPosesResult>(COMPUTE_PATH_THROUGH_POSES_ACTION, std::move(request));
}

// 대상마다 그 로봇의 주행을 모두 멈춘다 (누가 보냈든). 한 로봇이 안 닿아도 나머지는 선다
Task<Unit> NavigationModel::cancel() {
  const auto planner = actions_.open<ComputePathThroughPosesGoal, ComputePathThroughPosesFeedback, ComputePathThroughPosesResult>(COMPUTE_PATH_THROUGH_POSES_ACTION);
  const auto done = std::make_shared<srf_viz::core::Promise<Unit>>(topics_.dispatcher());
  actions_.cancel_goal_to_targets({NAVIGATE_TO_POSE_ACTION, NAVIGATE_THROUGH_POSES_ACTION}, [planner](const srf_engine::net::AppFilter& to) {
    try {
      (void)planner->send_goal(ComputePathThroughPosesGoal{}, {}, to);  // 목표 0 개 = 미리보기 경로도 지운다
    } catch (const std::exception&) {  // planner_server 가 없는 App: 지울 경로도 없다
    }
  }).then(lifetime_.guard(), [done](const srf_viz::core::Result<std::vector<srf_viz::core::TargetReply<bool>>>& replies) {
    if (!replies) return done->reject(replies.error());
    bool canceled = false;
    std::string failed;
    for (const auto& reply : replies.value()) {
      canceled = canceled || reply.value.value_or(false);
      if (!reply.value) failed += (failed.empty() ? "" : " · ") + (reply.name.empty() ? std::string("all") : reply.name) + " " + reply.error;
    }
    if (!failed.empty()) return done->reject(srf_viz::i18n::text("srf-nav.navigation_model.could_not_send_the_cancel", failed.c_str()));
    if (!canceled) return done->reject(srf_viz::tr("srf-nav.navigation_model.the_target_robots_have_no"));
    done->resolve(Unit{});
  });
  return done->task();
}

}  // namespace srf_nav::viz
