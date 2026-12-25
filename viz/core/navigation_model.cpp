#include "core/navigation_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

#include "core/nav_actions.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/core/frames.hpp"
#include "srf_viz/core/models/map/map_layer_set.hpp"
#include "srf_viz/core/robots.hpp"
#include "srf_viz/core/store.hpp"

namespace srf_nav::viz {

using srf_viz::core::Pose2;
using srf_viz::core::Task;
using srf_viz::core::Unit;
namespace msgs = srf_engine::msgs;

NavigationModel::NavigationModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store)
    : bus_(bus),
      slam_(store.topic<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      goal_(store.topic<msgs::String>("goal_status", srf_engine::QOS_LATCHED)),
      plan_(store.topic<msgs::Path>("plan", srf_engine::QOS_LATCHED)),
      preview_path_(std::make_shared<srf_viz::core::TopicSlot<msgs::Path>>("preview_path", store.dispatcher(), bus.robots())),
      actions_(std::make_shared<NavActions>(bus.node().context())) {
  register_codecs();  // nav2 액션이 peer 너머 로봇으로 간다
}

NavigationModel::~NavigationModel() = default;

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
  const std::string robot = bus_.robots().focus();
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
  if (!bus_.robots().focus().empty()) return {};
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
  if (!bus_.robots().focus().empty()) return localized();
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
  out.header = msgs::Header{bus_.node().now(), "map"};
  out.pose.position.x = pose.x;
  out.pose.position.y = pose.y;
  out.pose.orientation = srf_engine::math::from_yaw(pose.yaw);
  return out;
}

Task<Unit> NavigationModel::refuse(std::string why) const {
  return bus_.run([why = std::move(why)]() -> Unit { throw std::runtime_error(why); });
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
  bus_.publish("initialpose", message, srf_engine::QOS_DEFAULT);
  return std::nullopt;
}

Task<Unit> NavigationModel::go(Pose2 goal) {
  if (!localized()) return refuse(srf_viz::i18n::text("srf-nav.navigation_model.the_position_is_not_known", slam_status().c_str()));
  return bus_.run([actions = actions_, goal = stamped(goal), to = bus_.robots().target()] { actions->go(goal, to); });
}

Task<Unit> NavigationModel::preview(Pose2 goal) {
  return bus_.run([slot = preview_path_, actions = actions_, goal = stamped(goal), to = bus_.robots().target(), robot = bus_.robots().focus()] {
    slot->accept(robot, actions->plan(goal, to));
  });
}

Task<Unit> NavigationModel::go_waypoints() {
  if (waypoints_.empty()) return refuse(srf_viz::tr("srf-nav.common.no_waypoints"));
  if (!localized()) return refuse(srf_viz::i18n::text("srf-nav.navigation_model.the_position_is_not_known", slam_status().c_str()));
  std::vector<msgs::PoseStamped> goals;
  for (const auto& p : waypoints_) goals.push_back(stamped(p));
  return bus_.run([actions = actions_, goals = std::move(goals), to = bus_.robots().target()] { actions->go_through(goals, to); });
}

Task<Unit> NavigationModel::preview_waypoints() {
  if (waypoints_.empty()) return refuse(srf_viz::tr("srf-nav.common.no_waypoints"));
  std::vector<msgs::PoseStamped> goals;
  for (const auto& p : waypoints_) goals.push_back(stamped(p));
  return bus_.run([slot = preview_path_, actions = actions_, goals = std::move(goals), to = bus_.robots().target(), robot = bus_.robots().focus()] {
    slot->accept(robot, actions->plan_through(goals, to));
  });
}

Task<Unit> NavigationModel::cancel() {
  return bus_.run([actions = actions_, targets = bus_.robots().target_filters()] {
    if (!actions->cancel(targets)) throw std::runtime_error(srf_viz::tr("srf-nav.navigation_model.the_target_robots_have_no"));
  });
}

}  // namespace srf_nav::viz
