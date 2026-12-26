#include "srf_nav/nodes/planner_server_node.hpp"

#include "srf_nav/codecs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/nodes/list_plugins.hpp"

namespace srf_nav {

namespace {
double yaw_of(const srf_engine::msgs::Quaternion& q) { return srf_engine::math::yaw_of(q); }
}  // namespace

PlannerServerNode::PlannerServerNode(srf_engine::Context& context, CostmapNode& global_costmap, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters, PlannerRegistry registry)
    : Node(context, std::move(name), std::move(parameters)),
      costmap_(global_costmap),
      registry_(std::move(registry)),
      planner_plugins_(declare_parameter<std::vector<std::string>>(
          "planner_plugins", {"GridBased"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
          [](const std::vector<std::string>& values) { return !values.empty(); })),
      plan_topic_(declare_parameter<std::string>("plan_topic", "plan")),
      plan_3d_(declare_parameter<bool>("plan_3d", true)),
      keep_altitude_(declare_parameter<bool>("keep_altitude", false)),
      buffer_() {
  switch_topic(plan_topic_.value(), {.parameter = "enable_plan", .clear = true});  // 그리는 것이다: 주행은 액션의 답으로 경로를 받는다
  register_codecs();  // so remote peers can send these goals / calls
  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  for (const auto& id : planner_plugins_.value()) {
    const auto kind = declare_parameter<std::string>(
        id + ".plugin", "nav2_navfn_planner::NavfnPlanner", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
        [this](const std::string& value) { return registry_.contains(value); }).value();
    load_plugin(id, kind);
  }
  current_ = planners_.begin()->first;
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>(this->name() + "/list_plugins", [this](const srf_engine::msgs::String&) {
    std::lock_guard<std::mutex> lock(plugins_mutex_);
    return srf_engine::msgs::String{plugins_json(planners_, registry_, current_)};
  });
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>(this->name() + "/set_plugin", [this](const srf_engine::msgs::String& request) {
    return srf_engine::msgs::String{set_plugin_reply(set_plugin(request.data))};
  });
  create_service<srf_nav::IsPathValidRequest, srf_nav::IsPathValidResponse>(
      srf_nav::IS_PATH_VALID_SERVICE, [this](const srf_nav::IsPathValidRequest& request) { return is_path_valid(request); });
  action_ = std::make_unique<srf_engine::ActionServer<srf_nav::ComputePathToPoseGoal,
                                          srf_nav::ComputePathToPoseFeedback,
                                          srf_nav::ComputePathToPoseResult>>(
      *this, srf_nav::COMPUTE_PATH_TO_POSE_ACTION,
      [this](srf_engine::ServerGoalHandle<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback>& handle) {
        return compute_path(handle.goal());
      });
  through_action_ = std::make_unique<
      srf_engine::ActionServer<srf_nav::ComputePathThroughPosesGoal,
                   srf_nav::ComputePathThroughPosesFeedback,
                   srf_nav::ComputePathThroughPosesResult>>(
      *this, srf_nav::COMPUTE_PATH_THROUGH_POSES_ACTION,
      [this](srf_engine::ServerGoalHandle<srf_nav::ComputePathThroughPosesGoal,
                              srf_nav::ComputePathThroughPosesFeedback>& handle) {
        return compute_path_through_poses(handle.goal());
      });
  logger().info("planner_server: %zu plugins, costmap=%s", planners_.size(), costmap_.name().c_str());
}

PlannerServerNode::~PlannerServerNode() {
  if (action_) {
    action_->shutdown();
  }
  if (through_action_) {
    through_action_->shutdown();
  }
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void PlannerServerNode::load_plugin(const std::string& id, const std::string& type) {
  auto plugin = registry_.create(type);
  if (!plugin) {
    throw std::runtime_error("planner plugin not found: " + type);
  }
  plugin->configure(*this, id);
  planners_[id] = std::move(plugin);
  logger().info("planner %s: %s", id.c_str(), type.c_str());
}

std::string PlannerServerNode::set_plugin(const std::string& wanted) {
  std::lock_guard<std::mutex> lock(plugins_mutex_);
  std::string id = wanted;
  if (planners_.count(id) == 0) {
    if (!registry_.contains(wanted)) return "없는 플러그인: " + wanted;
    id = plugin_id(wanted);
    if (planners_.count(id) == 0) load_plugin(id, wanted);
  }
  current_ = id;
  logger().info("planner = %s", id.c_str());
  return "";
}

NavPlannerPlugin* PlannerServerNode::find_plugin(const std::string& id) const {
  std::lock_guard<std::mutex> lock(plugins_mutex_);
  const auto found = planners_.find(id.empty() ? current_ : id);
  return found == planners_.end() ? nullptr : found->second.get();
}

srf_nav::IsPathValidResponse PlannerServerNode::is_path_valid(const srf_nav::IsPathValidRequest& request) const {
  srf_nav::IsPathValidResponse response;
  const auto costmap = costmap_.costmap();
  const auto robot = costmap_.get_robot_pose();
  const auto& poses = request.path.poses;
  if (!costmap || !robot || poses.empty()) return response;
  const auto from_robot = [&](std::size_t i) { return std::hypot(poses[i].pose.position.x - robot->x, poses[i].pose.position.y - robot->y); };
  std::size_t closest = 0;
  for (std::size_t i = 1; i < poses.size(); ++i)
    if (from_robot(i) < from_robot(closest)) closest = i;
  std::vector<Pose2> starts{Pose2{robot->x, robot->y, 0.0}};  // 구간의 시작들: 로봇, 그리고 가운데 목표
  for (const auto& waypoint : request.waypoints)
    if (const auto at = pose_in_frame(waypoint, costmap_.global_frame())) starts.push_back(*at);
  const auto from_start = [&](const srf_engine::msgs::Point& p) {
    return std::any_of(starts.begin(), starts.end(), [&](const Pose2& s) { return std::hypot(p.x - s.x, p.y - s.y) <= 0.3; });
  };
  // 막혔다의 뜻은 계획할 때와 같게: 구간의 시작 0.3 m 안은 팽창 띠를 지나게 해 준다 (벽 옆에 선 로봇), 끝점은 계획이 tolerance 로 옮긴 목표 대신 넣은 것이라 안 본다
  for (std::size_t i = closest; i + 1 < poses.size(); ++i) {
    const auto cell = costmap->world_to_map(poses[i].pose.position.x, poses[i].pose.position.y);
    if (!cell) continue;
    const auto cost = costmap->cost(cell->first, cell->second);
    if (cost == LETHAL_OBSTACLE || (cost == INSCRIBED_INFLATED_OBSTACLE && !from_start(poses[i].pose.position)))
      response.is_valid = false, response.invalid_pose_indices.push_back(static_cast<std::int32_t>(i));
  }
  return response;
}

std::vector<std::string> PlannerServerNode::planner_ids() const {
  std::lock_guard<std::mutex> lock(plugins_mutex_);
  std::vector<std::string> ids;
  for (const auto& [id, planner] : planners_) {
    (void)planner;
    ids.push_back(id);
  }
  return ids;
}

std::optional<Pose2> PlannerServerNode::pose_in_frame(const srf_engine::msgs::PoseStamped& pose, const std::string& frame) const {
  const double yaw = yaw_of(pose.pose.orientation);
  if (pose.header.frame_id.empty() || pose.header.frame_id == frame) {
    return Pose2{pose.pose.position.x, pose.pose.position.y, yaw, pose.pose.position.z};
  }
  try {
    const srf_engine::msgs::TransformStamped transform = buffer_.lookup_transform(frame, pose.header.frame_id);
    const double offset = yaw_of(transform.transform.rotation);
    const double c = std::cos(offset);
    const double s = std::sin(offset);
    return Pose2{transform.transform.translation.x + c * pose.pose.position.x - s * pose.pose.position.y,
                 transform.transform.translation.y + s * pose.pose.position.x + c * pose.pose.position.y,
                 offset + yaw, transform.transform.translation.z + pose.pose.position.z};
  } catch (const srf_tf::TransformException&) {
    return std::nullopt;
  }
}

srf_nav::ComputePathToPoseResult PlannerServerNode::plan_path(
    const srf_nav::ComputePathToPoseGoal& goal) {
  const auto started = std::chrono::steady_clock::now();
  srf_nav::ComputePathToPoseResult result;
  NavPlannerPlugin* const planner = find_plugin(goal.planner_id);
  if (planner == nullptr) {
    result.error_code = srf_nav::ComputePathToPoseResult::INVALID_PLANNER;
    result.error_msg = "planner '" + goal.planner_id + "'가 없다";
    return result;
  }
  const auto costmap = costmap_.costmap();
  if (!costmap) {
    result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
    result.error_msg = "global_costmap에 지도가 아직 없다";
    return result;
  }
  const std::string frame = costmap_.global_frame();
  Pose2 start;
  if (goal.use_start) {
    const auto parsed = pose_in_frame(goal.start, frame);
    if (!parsed) {
      result.error_code = srf_nav::ComputePathToPoseResult::TF_ERROR;
      result.error_msg = "시작 좌표계 변환 실패";
      return result;
    }
    start = *parsed;
  } else {
    const auto pose = costmap_.get_robot_pose();
    if (!pose) {
      result.error_code = srf_nav::ComputePathToPoseResult::TF_ERROR;
      result.error_msg = "로봇 위치 TF가 없다";
      return result;
    }
    start = Pose2{pose->x, pose->y, pose->theta, costmap_.get_robot_z().value_or(0.0)};
  }
  auto target = pose_in_frame(goal.goal, frame);
  if (!target) {
    result.error_code = srf_nav::ComputePathToPoseResult::TF_ERROR;
    result.error_msg = "목표 좌표계 변환 실패";
    return result;
  }
  // shortcut: 높이 0 을 "높이 없음" 으로 읽는다 (바닥 z 0 으로는 못 보낸다), 착륙 목표가 필요해지면 목표에 높이 유무를 따로 싣는다
  if (keep_altitude_.value() && target->z == 0.0) target->z = start.z;  // 드론에 2D 목표 (z 0): 바닥으로 내려가지 않고 지금 높이로 간다
  try {
    // 높이까지 (드론): 높이 층 costmap 이면 3D 로 찾고, 아니면 2D 경로에 시작 → 목표 높이를 잇는다 (지상 로봇은 모두 0)
    std::unique_lock<std::mutex> lock(planning_);
    std::vector<srf_engine::msgs::Point> points = plan_3d_.value() ? planner->create_plan_3d(*costmap, start, *target)
                                                                  : planner->NavPlannerPlugin::create_plan_3d(*costmap, start, *target);  // 2D + 높이 잇기
    lock.unlock();
    if (points.empty()) {
      points.push_back(srf_engine::msgs::Point{target->x, target->y, target->z});
    }
    points.back() = {target->x, target->y, target->z};
    const double stamp = now();
    srf_engine::msgs::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = frame;
    path.poses.reserve(points.size());
    double previous_yaw = start.yaw;
    for (std::size_t index = 0; index < points.size(); ++index) {
      double yaw = target->yaw;
      if (index + 1 < points.size()) {
        const double dx = points[index + 1].x - points[index].x;
        const double dy = points[index + 1].y - points[index].y;
        // 제자리에서 오르내리는 마디 (3D) 는 앞 방향을 그대로 둔다
        yaw = dx == 0.0 && dy == 0.0 && points[index + 1].z != points[index].z ? previous_yaw : std::atan2(dy, dx);
      }
      previous_yaw = yaw;
      srf_engine::msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = points[index];
      pose.pose.orientation = srf_engine::math::from_yaw(yaw);
      path.poses.push_back(std::move(pose));
    }
    if (path.poses.size() > 2) {
      path.poses[path.poses.size() - 2].pose.orientation = srf_engine::math::from_yaw(target->yaw);
    }
    result.path = path;
  } catch (const PlannerError& error) {
    result.error_code = error.code;
    result.error_msg = error.what();
    logger().warn("경로 계획 실패 (%d): %s", error.code, error.what());
  } catch (const std::exception& error) {
    result.error_code = srf_nav::ComputePathToPoseResult::UNKNOWN;
    result.error_msg = error.what();
    logger().warn("경로 계획 실패: %s", error.what());
  }
  result.planning_time =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return result;
}

srf_nav::ComputePathToPoseResult PlannerServerNode::compute_path(
    const srf_nav::ComputePathToPoseGoal& goal) {
  const auto result = plan_path(goal);
  if (result.error_code == srf_nav::ComputePathToPoseResult::NONE) {
    publish(plan_topic_.value(), result.path, srf_engine::QOS_LATCHED);
  }
  return result;
}

srf_nav::ComputePathThroughPosesResult PlannerServerNode::compute_path_through_poses(
    const srf_nav::ComputePathThroughPosesGoal& goal) {
  const auto started = std::chrono::steady_clock::now();
  srf_nav::ComputePathThroughPosesResult result;
  if (goal.goals.empty()) {  // 갈 곳이 없다 = 경로도 없다: 그려 둔 미리보기를 지운다 (화면의 취소가 이것을 부른다)
    publish(plan_topic_.value(), srf_engine::msgs::Path{srf_engine::msgs::Header{now(), costmap_.global_frame()}, {}}, srf_engine::QOS_LATCHED);
    result.error_code = srf_nav::ComputePathThroughPosesResult::NO_VALID_PATH;
    result.error_msg = "goals가 비어 있다";
    return result;
  }
  srf_engine::msgs::PoseStamped current = goal.start;
  bool have_start = goal.use_start;
  std::vector<srf_engine::msgs::PoseStamped> combined;
  for (const auto& target : goal.goals) {
    srf_nav::ComputePathToPoseGoal segment;
    segment.goal = target;
    segment.planner_id = goal.planner_id;
    if (have_start) {
      segment.start = current;
      segment.use_start = true;
    }
    const auto planned = plan_path(segment);
    if (planned.error_code != srf_nav::ComputePathToPoseResult::NONE) {
      result.error_code = planned.error_code;
      result.error_msg = planned.error_msg;
      result.planning_time =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      return result;
    }
    std::vector<srf_engine::msgs::PoseStamped> poses = planned.path.poses;
    if (!combined.empty() && !poses.empty()) {
      const auto& last = combined.back().pose.position;
      const auto& first = poses.front().pose.position;
      if (last.x == first.x && last.y == first.y) {
        poses.erase(poses.begin());
      }
    }
    combined.insert(combined.end(), poses.begin(), poses.end());
    current = target;
    have_start = true;
  }
  if (combined.empty()) {
    result.error_code = srf_nav::ComputePathThroughPosesResult::NO_VALID_PATH;
    result.error_msg = "경로가 비어 있다";
    return result;
  }
  result.path.header = srf_engine::msgs::Header{now(), costmap_.global_frame()};
  result.path.poses = std::move(combined);
  result.planning_time =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  publish(plan_topic_.value(), result.path, srf_engine::QOS_LATCHED);
  return result;
}

}  // namespace srf_nav
