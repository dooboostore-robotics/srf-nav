#include "srf_nav/nodes/bt_navigator_node.hpp"

#include "srf_nav/codecs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_nav {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr const char* kReplaced = srf_engine::i18n::tr_later("srf-nav.result.replaced");

std::string status_name(srf_engine::GoalStatus status) {
  switch (status) {
    case srf_engine::GoalStatus::Accepted:
      return "accepted";
    case srf_engine::GoalStatus::Succeeded:
      return "succeeded";
    case srf_engine::GoalStatus::Canceled:
      return "canceled";
    case srf_engine::GoalStatus::Aborted:
      return "aborted";
    case srf_engine::GoalStatus::Rejected:
      return "rejected";
    case srf_engine::GoalStatus::Unknown:
      return "unknown";
  }
  return "unknown";
}
}  // namespace

BtNavigatorNode::BtNavigatorNode(srf_engine::Context& context, std::string name,
                         std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      replanning_period_(declare_parameter<double>("replanning_period", 1.0,
                                                  [](double value) { return value > 0.0; })),
      replan_through_poses_(declare_parameter<bool>("replan_through_poses", false)),
      number_of_recoveries_(declare_parameter<std::int64_t>(
          "number_of_recoveries", 3, [](std::int64_t value) { return value >= 0; })),
      recovery_backup_(declare_parameter<bool>("recovery_backup", true)),
      global_frame_(declare_parameter<std::string>("global_frame", "map")),
      robot_base_frame_(declare_parameter<std::string>("robot_base_frame", "base_footprint")),
      status_topic_(declare_parameter<std::string>("status_topic", "goal_status")) {
  switch_topic(status_topic_.value(), {.parameter = "enable_goal_status"});
  switch_topic("plan", {.clear = true});
  register_codecs();  // so remote peers can send these goals / calls
  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  planner_ = std::make_unique<PlannerClient>(*this, srf_nav::COMPUTE_PATH_TO_POSE_ACTION);
  controller_ = std::make_unique<ControllerClient>(*this, srf_nav::FOLLOW_PATH_ACTION);
  spin_ = std::make_unique<SpinClient>(*this, srf_nav::SPIN_ACTION);
  backup_ = std::make_unique<BackUpClient>(*this, srf_nav::BACKUP_ACTION);
  wait_ = std::make_unique<WaitClient>(*this, srf_nav::WAIT_ACTION);
  action_ = std::make_unique<srf_engine::ActionServer<srf_nav::NavigateToPoseGoal,
                                          srf_nav::NavigateToPoseFeedback,
                                          srf_nav::NavigateToPoseResult>>(
      *this, srf_nav::NAVIGATE_TO_POSE_ACTION,
      [this](NavigateHandle& handle) { return execute(handle); },
      [this](const srf_nav::NavigateToPoseGoal& goal) {
        (void)goal;
        preempt_.store(true);
        return true;
      });
  through_action_ = std::make_unique<
      srf_engine::ActionServer<srf_nav::NavigateThroughPosesGoal,
                   srf_nav::NavigateThroughPosesFeedback,
                   srf_nav::NavigateThroughPosesResult>>(
      *this, srf_nav::NAVIGATE_THROUGH_POSES_ACTION,
      [this](ThroughHandle& handle) { return execute_through(handle); },
      [this](const srf_nav::NavigateThroughPosesGoal& goal) {
        (void)goal;
        preempt_.store(true);
        return true;
      });
  logger().info("bt_navigator: global=%s robot=%s", global_frame_.value().c_str(),
                robot_base_frame_.value().c_str());
}

BtNavigatorNode::~BtNavigatorNode() {
  cancel_requested_.store(true);
  preempt_.store(true);
  if (const auto follow = current_follow()) {
    follow->cancel();
  }
  if (action_) {
    action_->shutdown();
  }
  if (through_action_) {
    through_action_->shutdown();
  }
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

std::shared_ptr<BtNavigatorNode::FollowHandle> BtNavigatorNode::current_follow() const {
  std::lock_guard<std::mutex> lock(follow_mutex_);
  return follow_handle_;
}

// preempt_ 하나로는 모자라다: 목표 둘이 연달아 오면 앞의 것이 시작하면서 preempt_ 를 지워, 뒤의 것을 두고 끝까지 달렸다.
// 그래서 줄 선 목표 (아직 큐에 있거나 execute_mutex_ 를 기다리는 것) 를 직접 센다
bool BtNavigatorNode::replaced() {
  return preempt_.load() || waiting_.load() > 0 || action_->pending() > 0 || through_action_->pending() > 0;
}

void BtNavigatorNode::set_follow(std::shared_ptr<FollowHandle> follow) {
  std::lock_guard<std::mutex> lock(follow_mutex_);
  follow_handle_ = std::move(follow);
}

std::optional<srf_engine::msgs::PoseStamped> BtNavigatorNode::robot_pose() const {
  try {
    const srf_engine::msgs::TransformStamped transform =
        buffer_.lookup_transform(global_frame_.value(), robot_base_frame_.value());
    srf_engine::msgs::PoseStamped pose;
    pose.header = srf_engine::msgs::Header{now(), global_frame_.value()};
    pose.pose.position = {transform.transform.translation.x, transform.transform.translation.y, 0.0};
    pose.pose.orientation = transform.transform.rotation;
    return pose;
  } catch (const srf_tf::TransformException&) {
    return std::nullopt;
  }
}

void BtNavigatorNode::publish_status(const std::string& text) {
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (text == last_status_) {
      return;
    }
    last_status_ = text;
  }
  publish(status_topic_.value(), srf_engine::msgs::String{text}, srf_engine::QOS_LATCHED);
  logger().info("bt_navigator: %s", text.c_str());
}

void BtNavigatorNode::publish_empty_plan() {
  srf_engine::msgs::Path path;
  path.header = srf_engine::msgs::Header{now(), global_frame_.value()};
  publish("plan", std::move(path), srf_engine::QOS_LATCHED);
}

srf_nav::ComputePathToPoseResult BtNavigatorNode::plan_segment(
    const srf_engine::msgs::PoseStamped& start, const srf_engine::msgs::PoseStamped& goal) {
  srf_nav::ComputePathToPoseResult result;
  try {
    srf_nav::ComputePathToPoseGoal request;
    request.goal = goal;
    request.start = start;
    request.use_start = true;
    const auto handle = planner_->send_goal(request);
    const srf_engine::ActionResult action_result = handle->result(30.0);
    if (action_result.status != srf_engine::GoalStatus::Succeeded || !action_result.result.has_value()) {
      result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.no_planner_result") + std::string(" (") + status_name(action_result.status) + ")";
      return result;
    }
    return std::any_cast<srf_nav::ComputePathToPoseResult>(action_result.result);
  } catch (const std::exception& error) {
    result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
    result.error_msg = error.what();
    return result;
  }
}

srf_nav::ComputePathToPoseResult BtNavigatorNode::plan_goal(const srf_engine::msgs::PoseStamped& goal) {
  srf_nav::ComputePathToPoseResult result;
  try {
    srf_nav::ComputePathToPoseGoal request;
    request.goal = goal;
    const auto handle = planner_->send_goal(request);
    const srf_engine::ActionResult action_result = handle->result(30.0);
    if (action_result.status != srf_engine::GoalStatus::Succeeded || !action_result.result.has_value()) {
      result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.no_planner_result") + std::string(" (") + status_name(action_result.status) + ")";
      return result;
    }
    return std::any_cast<srf_nav::ComputePathToPoseResult>(action_result.result);
  } catch (const std::exception& error) {
    result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
    result.error_msg = error.what();
    return result;
  }
}

bool BtNavigatorNode::path_valid(const srf_engine::msgs::Path& path, const std::vector<srf_engine::msgs::PoseStamped>& goals) {
  try {
    return call_service<srf_nav::IsPathValidRequest, srf_nav::IsPathValidResponse>(srf_nav::IS_PATH_VALID_SERVICE, srf_nav::IsPathValidRequest{path, {goals.begin(), goals.end() - 1}}).is_valid;
  } catch (const std::exception& error) {
    logger().warn("cannot ask is_path_valid: %s", error.what());
    return true;
  }
}

std::optional<srf_engine::msgs::Path> BtNavigatorNode::plan_through(
    const std::vector<srf_engine::msgs::PoseStamped>& goals) {
  const auto start = robot_pose();
  if (!start) {
    logger().warn("goal_poses: the position of the robot is not known");
    return std::nullopt;
  }
  srf_engine::msgs::PoseStamped current = *start;
  std::vector<srf_engine::msgs::PoseStamped> combined;
  for (const auto& goal : goals) {
    if (cancel_requested_.load()) {
      return std::nullopt;
    }
    const auto plan = plan_segment(current, goal);
    if (plan.error_code != srf_nav::ComputePathToPoseResult::NONE) {
      logger().warn("goal_poses: planning failed (%d): %s", plan.error_code, plan.error_msg.c_str());
      return std::nullopt;
    }
    std::vector<srf_engine::msgs::PoseStamped> poses = plan.path.poses;
    if (!combined.empty() && !poses.empty()) {
      const auto& last = combined.back().pose.position;
      const auto& first = poses.front().pose.position;
      if (last.x == first.x && last.y == first.y) {
        poses.erase(poses.begin());
      }
    }
    combined.insert(combined.end(), poses.begin(), poses.end());
    current = goal;
  }
  if (combined.empty() || cancel_requested_.load()) {
    return std::nullopt;
  }
  srf_engine::msgs::Path path;
  path.header = srf_engine::msgs::Header{now(), global_frame_.value()};
  path.poses = std::move(combined);
  return path;
}

srf_nav::NavigateThroughPosesResult BtNavigatorNode::execute_through(ThroughHandle& handle) {
  ++waiting_;
  std::lock_guard<std::mutex> execution(execute_mutex_);
  --waiting_;
  srf_nav::NavigateThroughPosesResult result;
  // 새 목표에 밀려 끝난 앞 목표의 FollowPath 는 아직 돈다 (끊김 없이 넘겨받으려고). 이 목표가 넘겨받지 못하고 끝나면 세운다
  struct StopPrevious {
    BtNavigatorNode& node;
    bool armed = true;
    ~StopPrevious() {
      if (!armed) return;
      if (const auto previous = node.current_follow()) {
        previous->cancel();
        node.set_follow(nullptr);
      }
    }
  } stop_previous{*this};
  preempt_.store(false);
  cancel_requested_.store(false);
  if (handle.is_cancel_requested()) {
    result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
    return result;
  }
  std::vector<srf_engine::msgs::PoseStamped> goals = handle.goal().poses;  // 아직 지나지 않은 것만 남긴다 (다시 계획할 때)
  if (goals.empty()) {
    result.error_code = srf_nav::NavigateThroughPosesResult::UNKNOWN;
    result.error_msg = srf_engine::i18n::english("srf-nav.result.no_poses");
    return result;
  }
  const double began = now();
  std::uint32_t waypoint = 0, passed = 0;  // passed: 다시 계획하며 뺀 목표 수 (feedback 의 번호는 처음 목록 그대로)
  const std::size_t count = goals.size();
  publish_status("planning");
  auto combined = plan_through(goals);
  if (!combined || cancel_requested_.load()) {
    publish_status("plan failed");
    result.error_code = srf_nav::NavigateThroughPosesResult::UNKNOWN;
    result.error_msg = srf_engine::i18n::english("srf-nav.result.planning_failed");
    return result;
  }
  logger().info("navigate_through_poses: combined path %zu poses", combined->poses.size());
  publish("plan", *combined, srf_engine::QOS_LATCHED);
  std::shared_ptr<FollowHandle> follow;
  try {
    srf_nav::FollowPathGoal request;
    request.path = *combined;
    follow = controller_->send_goal(request);
  } catch (const std::exception& error) {
    result.error_code = srf_nav::NavigateThroughPosesResult::UNKNOWN;
    result.error_msg = error.what();
    return result;
  }
  set_follow(follow);
  stop_previous.armed = false;
  publish_status("following");
  double checked_at = now();
  for (;;) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (cancel_requested_.load() || handle.is_cancel_requested()) {
      follow->cancel();
      set_follow(nullptr);
      publish_empty_plan();
      publish_status("canceled");
      result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
      return result;
    }
    if (replaced()) {
      result.error_msg = srf_engine::i18n::english(kReplaced);
      return result;
    }
    if (follow->status() != srf_engine::GoalStatus::Accepted) {
      const srf_engine::ActionResult action_result = follow->result(5.0);
      int code = srf_nav::FollowPathResult::UNKNOWN;
      std::string message = srf_engine::i18n::english("srf-nav.result.no_controller_result") + std::string(" (") + status_name(action_result.status) + ")";
      if (action_result.result.has_value()) {
        try {
          const auto follow_result = std::any_cast<srf_nav::FollowPathResult>(action_result.result);
          code = follow_result.error_code;
          message = follow_result.error_msg;
        } catch (const std::bad_any_cast&) {
        }
      }
      set_follow(nullptr);
      publish_empty_plan();
      if (code == srf_nav::FollowPathResult::NONE && message != srf_engine::i18n::english(kReplaced)) {
        publish_status("reached");
        logger().info("navigate_through_poses: %zu goals reached", count);
        return result;
      }
      publish_status("failed");
      result.error_code = code;
      result.error_msg = message;
      logger().warn("navigate_through_poses failed (%d): %s", code, message.c_str());
      return result;
    }
    // nav2 navigate_through_poses 의 BT 처럼: 경로가 아직 되면 (IsPathValid) 그대로 두고, 막혔으면 지난 목표를 빼고 (RemovePassedGoals) 다시 계획한다.
    //   길이 없으면 세우고 실패로 끝낸다 — 막힌 옛 경로를 계속 밀고 가지 않는다
    if (replan_through_poses_.value() && now() - checked_at >= replanning_period_.value()) {
      checked_at = now();
      if (!path_valid(*combined, goals)) {
        logger().info("navigate_through_poses: the path is blocked, planning again (goals left: %zu)", goals.size() - waypoint);
        goals.erase(goals.begin(), goals.begin() + waypoint);
        passed += waypoint;
        waypoint = 0;
        auto replanned = plan_through(goals);
        if (!replanned || !path_valid(*replanned, goals)) {  // 새 경로도 막혔다 = 목표 자리가 막혔다 — 매 주기 다시 계획하며 제자리에 서 있지 않는다
          if (cancel_requested_.load() || handle.is_cancel_requested()) continue;
          follow->cancel();
          set_follow(nullptr);
          publish_empty_plan();
          publish_status("plan failed");
          result.error_code = srf_nav::NavigateThroughPosesResult::UNKNOWN;
          result.error_msg = srf_engine::i18n::english("srf-nav.result.planning_failed");
          return result;
        }
        combined = std::move(replanned);
        publish("plan", *combined, srf_engine::QOS_LATCHED);
        try {
          srf_nav::FollowPathGoal request;
          request.path = *combined;
          follow = controller_->send_goal(request);
          set_follow(follow);
        } catch (const std::exception& error) {
          logger().warn("cannot send the new path: %s", error.what());
        }
      }
    }
    if (const auto pose = robot_pose()) {
      while (waypoint + 1 < goals.size() &&
             std::hypot(goals[waypoint].pose.position.x - pose->pose.position.x,
                        goals[waypoint].pose.position.y - pose->pose.position.y) < 0.25) {
        ++waypoint;
      }
      handle.publish_feedback(
          through_feedback(goals.back(), began, 0, passed + waypoint, *pose, pose));
    }
  }
}

void BtNavigatorNode::recover() {
  publish_status("recovering");
  logger().info("recovery: spin");
  if (cancel_requested_.load()) {
    return;
  }
  try {
    srf_nav::SpinGoal goal;
    goal.target_yaw = kPi;
    goal.time_allowance = 5.0;
    spin_->send_goal(goal)->result(10.0);
  } catch (const std::exception& error) {
    logger().warn("recovery spin failed: %s", error.what());
  }
  if (cancel_requested_.load()) {
    return;
  }
  if (!recovery_backup_.value()) {
    logger().info("recovery: backup (disabled)");
  } else {
    logger().info("recovery: backup");
    try {
      srf_nav::BackUpGoal goal;
      goal.backup_dist = 0.5;
      goal.backup_speed = 0.1;
      goal.time_allowance = 5.0;
      backup_->send_goal(goal)->result(10.0);
    } catch (const std::exception& error) {
      logger().warn("recovery backup failed: %s", error.what());
    }
  }
  if (cancel_requested_.load()) {
    return;
  }
  logger().info("recovery: wait");
  try {
    srf_nav::WaitGoal goal;
    goal.wait_duration = 1.0;
    wait_->send_goal(goal)->result(5.0);
  } catch (const std::exception& error) {
    logger().warn("recovery wait failed: %s", error.what());
  }
}

srf_nav::NavigateToPoseFeedback BtNavigatorNode::feedback(const srf_engine::msgs::PoseStamped& goal,
                                                         double began, int recoveries) const {
  srf_nav::NavigateToPoseFeedback message;
  message.navigation_time = now() - began;
  message.number_of_recoveries = recoveries;
  if (const auto pose = robot_pose()) {
    message.current_pose = *pose;
    message.distance_remaining =
        std::hypot(goal.pose.position.x - pose->pose.position.x,
                   goal.pose.position.y - pose->pose.position.y);
  }
  return message;
}

srf_nav::NavigateThroughPosesFeedback BtNavigatorNode::through_feedback(
    const srf_engine::msgs::PoseStamped& goal, double began, int recoveries, std::uint32_t waypoint,
    const srf_engine::msgs::PoseStamped& current, const std::optional<srf_engine::msgs::PoseStamped>& robot) const {
  srf_nav::NavigateThroughPosesFeedback message;
  message.navigation_time = now() - began;
  message.number_of_recoveries = recoveries;
  message.current_waypoint = waypoint;
  message.current_pose = current;
  if (robot) {
    message.distance_remaining =
        std::hypot(goal.pose.position.x - robot->pose.position.x,
                   goal.pose.position.y - robot->pose.position.y);
  }
  return message;
}

srf_nav::NavigateToPoseResult BtNavigatorNode::execute(NavigateHandle& handle) {
  ++waiting_;
  std::lock_guard<std::mutex> execution(execute_mutex_);
  --waiting_;
  srf_nav::NavigateToPoseResult result;
  // 새 목표에 밀려 끝난 앞 목표의 FollowPath 는 아직 돈다 (끊김 없이 넘겨받으려고). 이 목표가 넘겨받지 못하고 끝나면 세운다
  struct StopPrevious {
    BtNavigatorNode& node;
    bool armed = true;
    ~StopPrevious() {
      if (!armed) return;
      if (const auto previous = node.current_follow()) {
        previous->cancel();
        node.set_follow(nullptr);
      }
    }
  } stop_previous{*this};
  preempt_.store(false);
  cancel_requested_.store(false);
  if (handle.is_cancel_requested()) {
    result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
    return result;
  }
  const srf_engine::msgs::PoseStamped goal = handle.goal().pose;
  const double began = now();
  int recoveries = 0;
  auto plan = plan_goal(goal);
  if (plan.error_code != srf_nav::ComputePathToPoseResult::NONE) {
    publish_status("plan failed");
    result.error_code = plan.error_code;
    result.error_msg = plan.error_msg;
    logger().warn("navigation failed (%d): %s", plan.error_code, plan.error_msg.c_str());
    return result;
  }
  std::shared_ptr<FollowHandle> follow;
  try {
    srf_nav::FollowPathGoal request;
    request.path = plan.path;
    follow = controller_->send_goal(request);
  } catch (const std::exception& error) {
    result.error_code = srf_nav::NavigateToPoseResult::UNKNOWN;
    result.error_msg = error.what();
    return result;
  }
  set_follow(follow);
  stop_previous.armed = false;
  publish_status("following");
  double planned_at = now();
  for (;;) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (cancel_requested_.load() || handle.is_cancel_requested()) {
      follow->cancel();
      set_follow(nullptr);
      publish_empty_plan();
      publish_status("canceled");
      result.error_code = srf_nav::NavigateToPoseResult::NONE;
      result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
      return result;
    }
    if (replaced()) {
      result.error_code = srf_nav::NavigateToPoseResult::NONE;
      result.error_msg = srf_engine::i18n::english(kReplaced);
      return result;
    }
    if (follow->status() != srf_engine::GoalStatus::Accepted) {
      const srf_engine::ActionResult action_result = follow->result(5.0);
      int code = srf_nav::FollowPathResult::UNKNOWN;
      std::string message = srf_engine::i18n::english("srf-nav.result.no_controller_result") + std::string(" (") + status_name(action_result.status) + ")";
      if (action_result.result.has_value()) {
        try {
          const auto follow_result =
              std::any_cast<srf_nav::FollowPathResult>(action_result.result);
          code = follow_result.error_code;
          message = follow_result.error_msg;
        } catch (const std::bad_any_cast&) {
        }
      }
      if (code == srf_nav::FollowPathResult::NONE && message != srf_engine::i18n::english(kReplaced)) {
        publish_empty_plan();
        publish_status("reached");
        logger().info("goal reached: (%.2f, %.2f)", goal.pose.position.x, goal.pose.position.y);
        result.error_code = srf_nav::NavigateToPoseResult::NONE;
        return result;
      }
      if (code == srf_nav::FollowPathResult::NONE) {
        continue;
      }
      if (recoveries >= number_of_recoveries_.value()) {
        publish_empty_plan();
        publish_status("failed");
        result.error_code = code;
        result.error_msg = message;
        logger().warn("navigation failed (%d): %s", code, message.c_str());
        return result;
      }
      ++recoveries;
      recover();
      if (cancel_requested_.load()) {
        result.error_code = srf_nav::NavigateToPoseResult::NONE;
        result.error_msg = srf_engine::i18n::english("srf-nav.result.canceled");
        return result;
      }
      logger().warn("following failed (%d: %s): planning again (%d/%lld)", code, message.c_str(),
                    recoveries, static_cast<long long>(number_of_recoveries_.value()));
      planned_at = -std::numeric_limits<double>::infinity();
    }
    if (now() - planned_at >= replanning_period_.value()) {
      logger().info("replanning (period %.1fs)", replanning_period_.value());
      plan = plan_goal(goal);
      planned_at = now();
      if (plan.error_code != srf_nav::ComputePathToPoseResult::NONE) {
        if (follow->status() != srf_engine::GoalStatus::Accepted) {
          result.error_code = plan.error_code;
          result.error_msg = plan.error_msg;
          logger().warn("navigation failed (%d): %s", plan.error_code, plan.error_msg.c_str());
          return result;
        }
      } else {
        try {
          srf_nav::FollowPathGoal request;
          request.path = plan.path;
          follow = controller_->send_goal(request);
          set_follow(follow);
        } catch (const std::exception& error) {
          logger().warn("cannot send the new path: %s", error.what());
        }
      }
    }
    handle.publish_feedback(feedback(goal, began, recoveries));
  }
}

}  // namespace srf_nav
