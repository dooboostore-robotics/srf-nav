#include "srf_nav/nodes/controller_server_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/nodes/list_plugins.hpp"

namespace srf_nav {

namespace {
double yaw_of(const srf_engine::msgs::Quaternion& q) { return srf_engine::math::yaw_of(q); }
}  // namespace

bool ControllerServerNode::ProgressChecker::check(const Pose2& pose, double now) {
  if (!baseline) {
    baseline = std::make_pair(pose, now);
    return true;
  }
  const bool moved =
      std::hypot(pose.x - baseline->first.x, pose.y - baseline->first.y) > required_movement_radius.value() ||
      std::abs(pose.z - baseline->first.z) > required_movement_radius.value();  // 오르내림도 움직임이다 (드론)
  const bool turned = std::abs(wrap_angle(pose.yaw - baseline->first.yaw)) > required_angle.value();
  if (moved || turned) {
    baseline = std::make_pair(pose, now);
    return true;
  }
  return now - baseline->second <= movement_time_allowance.value();
}

ControllerServerNode::ControllerServerNode(srf_engine::Context& context, CostmapNode& local_costmap, std::string name,
                                   std::map<std::string, srf_engine::ParamValue> parameters,
                                   ControllerRegistry registry)
    : Node(context, std::move(name), std::move(parameters)),
      costmap_(local_costmap),
      registry_(std::move(registry)),
      controller_plugins_(declare_parameter<std::vector<std::string>>(
          "controller_plugins", {"FollowPath"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
          [](const std::vector<std::string>& values) { return !values.empty(); })),
      // 서비스로 바꾸면 박자 타이머를 새 주기로 다시 만든다
      controller_frequency_(declare_parameter<double>("controller_frequency", 20.0,
                                                      [](double value) { return value > 0.0; },
                                                      [this](double rate) {
                                                        tick_timer_.cancel();
                                                        tick_timer_ = create_timer(1.0 / rate, [this] { on_tick(); });
                                                      })),
      odom_topic_(declare_parameter<std::string>("odom_topic", "odom", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      cmd_vel_topic_(declare_parameter<std::string>("cmd_vel_topic", "cmd_vel")),
      local_plan_topic_(declare_parameter<std::string>("local_plan_topic", "local_plan")),
      final_rotation_gain_(declare_parameter<double>("final_rotation_gain", 1.5,
                                                     [](double value) { return value > 0.0; })),
      final_rotation_speed_(declare_parameter<double>("final_rotation_speed", 0.8,
                                                      [](double value) { return value > 0.0; })),
      max_linear_accel_(declare_parameter<double>("max_linear_accel", 0.0,
                                                 [](double value) { return value >= 0.0; })),
      max_angular_accel_(declare_parameter<double>("max_angular_accel", 0.0,
                                                  [](double value) { return value >= 0.0; })),
      xy_goal_tolerance_(declare_parameter<double>("general_goal_checker.xy_goal_tolerance", 0.25,
                                                   [](double value) { return value > 0.0; })),
      yaw_goal_tolerance_(declare_parameter<double>("general_goal_checker.yaw_goal_tolerance", 0.25,
                                                    [](double value) { return value > 0.0; })),
      startup_wait_(declare_parameter<double>("startup_wait", 1.0,
                                              [](double value) { return value >= 0.0; })),
      failure_tolerance_(declare_parameter<double>("failure_tolerance", 0.0, [](double value) { return value >= 0.0 || value == -1.0; })),
      max_vel_z_(declare_parameter<double>("max_vel_z", 0.0, [](double value) { return value >= 0.0; })),
      altitude_gain_(declare_parameter<double>("altitude_gain", 1.0, [](double value) { return value > 0.0; })),
      altitude_lookahead_dist_(declare_parameter<double>("altitude_lookahead_dist", 0.5, [](double value) { return value >= 0.0; })),
      z_goal_tolerance_(declare_parameter<double>("general_goal_checker.z_goal_tolerance", 0.15,
                                                  [](double value) { return value > 0.0; })) {
  progress_checker_.required_movement_radius =
      declare_parameter<double>("progress_checker.required_movement_radius", 0.5,
                                [](double value) { return value > 0.0; });
  progress_checker_.movement_time_allowance =
      declare_parameter<double>("progress_checker.movement_time_allowance", 10.0,
                                [](double value) { return value > 0.0; });
  progress_checker_.required_angle =
      declare_parameter<double>("progress_checker.required_angle", 0.5,
                                [](double value) { return value > 0.0; });
  for (const auto& id : controller_plugins_.value()) {
    const auto kind = declare_parameter<std::string>(
        id + ".plugin", "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
        [this](const std::string& value) { return registry_.contains(value); }).value();
    load_plugin(id, kind);
  }
  current_ = controller_plugins_.value().front();
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>(this->name() + "/list_plugins", [this](const srf_engine::msgs::String&) {
    std::lock_guard<std::mutex> lock(plugins_mutex_);
    return srf_engine::msgs::String{plugins_json(controllers_, registry_, current_)};
  });
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>(this->name() + "/set_plugin", [this](const srf_engine::msgs::String& request) {
    return srf_engine::msgs::String{set_plugin_reply(set_plugin(request.data))};
  });
  odom_subscription_ = subscribe<srf_engine::msgs::Odometry>(
      odom_topic_.value(), [this](const srf_engine::msgs::Odometry& odom) { on_odom(odom); }, srf_engine::QOS_SENSOR_DATA);
  // Nav2처럼 speed_filter가 내는 속도 제한을 따른다 (지도 마커의 "speed" 구역).
  speed_limit_subscription_ = subscribe<srf_nav::SpeedLimit>(
      declare_parameter<std::string>("speed_limit_topic", "speed_limit", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value(),
      [this](const srf_nav::SpeedLimit& limit) {
        speed_limit_.store(limit.speed_limit);
        speed_limit_percentage_.store(limit.percentage);
      },
      srf_engine::QOS_LATCHED);
  switch_topic(cmd_vel_topic_.value(), {.parameter = "enable_cmd_vel", .warning = "로봇이 경로를 따라가지 않는다 (목표는 살아 있다 — 켜면 다시 간다)"});
  switch_topic(local_plan_topic_.value(), {.parameter = "enable_local_plan"});
  tick_timer_ = create_timer(1.0 / controller_frequency_.value(), [this] { on_tick(); });
  action_ = std::make_unique<srf_engine::ActionServer<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback,
                                          srf_nav::FollowPathResult>>(
      *this, srf_nav::FOLLOW_PATH_ACTION,
      [this](srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>& handle) {
        return run(handle.goal(), &handle);
      },
      [this](const srf_nav::FollowPathGoal& goal) {
        (void)goal;
        preempt_.store(true);
        return true;
      });
}

ControllerServerNode::~ControllerServerNode() {
  shutdown();  // 타이머 콜백이 멤버를 만지기 전에 멈춘다
  if (action_) {
    action_->shutdown();
  }
}

void ControllerServerNode::load_plugin(const std::string& id, const std::string& type) {
  auto plugin = registry_.create(type);
  if (!plugin) {
    throw std::runtime_error("controller plugin not found: " + type);
  }
  plugin->set_registry(&registry_);
  // nav2의 configure(parent, ...)와 같이 서버가 아니라 parent Node로 넘긴다.
  // *this는 ControllerServerNode지만 플러그인 계약은 Node&다 (슬라이싱 없음).
  plugin->configure(*this, id);
  controllers_[id] = std::move(plugin);
  logger().info("controller %s: %s", id.c_str(), type.c_str());
}

std::string ControllerServerNode::set_plugin(const std::string& wanted) {
  std::lock_guard<std::mutex> lock(plugins_mutex_);
  std::string id = wanted;
  if (controllers_.count(id) == 0) {
    if (!registry_.contains(wanted)) return "없는 플러그인: " + wanted;
    id = plugin_id(wanted);
    if (controllers_.count(id) == 0) load_plugin(id, wanted);
  }
  current_ = id;
  logger().info("controller = %s", id.c_str());
  return "";
}

NavControllerPlugin* ControllerServerNode::find_plugin(const std::string& id) const {
  std::lock_guard<std::mutex> lock(plugins_mutex_);
  const auto found = controllers_.find(id.empty() ? current_ : id);
  return found == controllers_.end() ? nullptr : found->second.get();
}

void ControllerServerNode::on_tick() {
  {
    std::lock_guard<std::mutex> lock(tick_mutex_);
    ++tick_seq_;
  }
  tick_cv_.notify_all();
}

void ControllerServerNode::on_odom(const srf_engine::msgs::Odometry& odom) {
  std::lock_guard<std::mutex> lock(velocity_mutex_);
  velocity_ = Velocity{odom.twist.twist.linear.x, odom.twist.twist.angular.z, odom.twist.twist.linear.y, odom.twist.twist.linear.z};
}

void ControllerServerNode::stop() {
  last_command_ = Velocity{};
  publish(cmd_vel_topic_.value(), srf_engine::msgs::Twist{}, srf_engine::QOS_CMD_VEL);
}

srf_nav::FollowPathResult ControllerServerNode::fail(int code, const std::string& message) {
  stop();
  logger().warn("경로 따라가기 실패 (%d): %s", code, message.c_str());
  srf_nav::FollowPathResult result;
  result.error_code = code;
  result.error_msg = message;
  return result;
}

std::vector<Pose2> ControllerServerNode::transform_path(const std::vector<Pose2>& path,
                                                    const std::string& source,
                                                    const std::string& target) const {
  if (source == target) {
    return path;
  }
  const srf_engine::msgs::TransformStamped transform = costmap_.buffer().lookup_transform(target, source);
  const double yaw = yaw_of(transform.transform.rotation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  std::vector<Pose2> result;
  result.reserve(path.size());
  for (const auto& point : path) {
    result.push_back(Pose2{transform.transform.translation.x + c * point.x - s * point.y,
                           transform.transform.translation.y + s * point.x + c * point.y,
                           point.yaw + yaw, transform.transform.translation.z + point.z});
  }
  return result;
}

srf_nav::FollowPathResult ControllerServerNode::follow_path(
    const srf_nav::FollowPathGoal& goal) {
  return run(goal, nullptr);
}

srf_nav::FollowPathResult ControllerServerNode::run(
    const srf_nav::FollowPathGoal& goal,
    srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle) {
  srf_nav::FollowPathResult result;
  NavControllerPlugin* controller = find_plugin(goal.controller_id);
  if (controller == nullptr) {
    return fail(srf_nav::FollowPathResult::INVALID_CONTROLLER,
                "컨트롤러 '" + goal.controller_id + "'가 없다");
  }
  const std::string frame = costmap_.global_frame();
  if (goal.path.poses.empty()) {
    return fail(srf_nav::FollowPathResult::INVALID_PATH, "빈 경로");
  }
  const std::string path_frame = goal.path.header.frame_id.empty() ? frame : goal.path.header.frame_id;
  if (!costmap_.buffer().can_transform(frame, path_frame)) {
    return fail(srf_nav::FollowPathResult::TF_ERROR,
                "경로 좌표계 " + path_frame + "를 costmap 좌표계 " + frame + "로 바꿀 수 없다");
  }
  std::vector<Pose2> original;
  original.reserve(goal.path.poses.size());
  for (const auto& pose : goal.path.poses) {
    original.push_back(
        Pose2{pose.pose.position.x, pose.pose.position.y, yaw_of(pose.pose.orientation), pose.pose.position.z});
  }
  const double started = now();
  if (!path_update_) last_valid_cmd_time_ = started;  // 재계획마다 새로 세면 막힌 채 영영 기다린다
  preempt_.store(false);
  // preempt_ 만 보면 경로 둘이 연달아 왔을 때 앞의 것이 여기서 플래그를 지워, 뒤의 것을 두고 끝까지 달린다 — 줄 선 경로도 본다
  const auto replaced = [this] { return preempt_.load() || (action_ && action_->pending() > 0); };
  // Nav2 와 같이: 같은 목표의 새 경로 (BT 재계획) 는 경로만 바꾼다 — 진행 검사를 처음부터 다시 하지 않는다.
  //   (재계획마다 초기화하면 서 있어도 "움직이지 못했다" 가 영영 안 나와 복구도 안 돌았다)
  if (!path_update_) progress_checker_.reset();
  if (!path_update_ || (xy_reached_ && std::hypot(original.back().x - xy_reached_->x, original.back().y - xy_reached_->y) > 0.01)) {
    xy_reached_.reset();
  }
  path_update_ = false;
  int computed = 0, waited_costmap = 0, loops = 0, rotations = 0;  // 진단: 이 경로로 몇 번 속도를 냈나, costmap·자세를 기다린 횟수
  const double period = 1.0 / controller_frequency_.value();
  std::optional<std::tuple<double, double, double, double>> cached_key;
  std::vector<Pose2> cached_path = original;
  std::size_t progress = 0;  // 이 경로에서 지나온 곳 (그 앞은 버린다)
  std::int64_t tick = 0;
  double refused_at = -1.0;  // failure_tolerance 로 서 있는 까닭을 1 s 에 한 번 남긴다
  for (;;) {
    std::uint64_t sequence = 0;
    {
      std::lock_guard<std::mutex> lock(tick_mutex_);
      sequence = tick_seq_;
    }
    {
      std::unique_lock<std::mutex> lock(tick_mutex_);
      tick_cv_.wait_for(lock, std::chrono::milliseconds(200), [&] {
        return tick_seq_ != sequence || replaced();
      });
    }
    if (handle && handle->is_cancel_requested()) {
      stop();
      result.error_code = srf_nav::FollowPathResult::NONE;
      result.error_msg = "취소";
      return result;
    }
    ++loops;
    controller = find_plugin(goal.controller_id);  // 달리는 중에 set_plugin 으로 바꿨으면 이 박자부터 그것으로
    if (replaced()) {
      if (computed == 0) {
        logger().warn("새 경로로 바뀌었다 — 이 경로로는 속도를 한 번도 못 냈다 (돈 횟수 %d · costmap·자세 기다림 %d · 끝 방향 돌기 %d, %.2fs)", loops, waited_costmap,
                      rotations, now() - started);
      }
      path_update_ = true;
      result.error_code = srf_nav::FollowPathResult::NONE;
      result.error_msg = "새 경로로 바뀌었다";
      return result;
    }
    const auto costmap = costmap_.costmap();
    const auto pose_value = costmap_.get_robot_pose();
    if (!costmap || !pose_value) {
      ++waited_costmap;
      last_valid_cmd_time_ = now();
      if (now() - started <= startup_wait_.value()) {
        continue;
      }
      return fail(srf_nav::FollowPathResult::TF_ERROR,
                  "local_costmap이 없거나 로봇 위치(TF)를 모른다");
    }
    const Pose2 pose{pose_value->x, pose_value->y, pose_value->theta, costmap_.get_robot_z().value_or(0.0)};
    std::vector<Pose2> path;
    if (path_frame == frame) {
      path = original;
    } else {
      try {
        const auto transform = costmap_.buffer().lookup_transform(frame, path_frame).transform;
        const std::tuple<double, double, double, double> key{
            transform.translation.x, transform.translation.y, yaw_of(transform.rotation), transform.translation.z};
        if (!cached_key || key != *cached_key) {
          cached_key = key;
          cached_path = transform_path(original, path_frame, frame);
        }
        path = cached_path;
      } catch (const srf_tf::TransformException& error) {
        return fail(srf_nav::FollowPathResult::TF_ERROR, error.what());
      }
    }
    progress = advance_along_path(pose, path, std::min(progress, path.size() - 1), 1.0);  // shortcut: 1 m 고정 창 — 위치가 1 m 넘게 튀면 못 따라잡는다, 그러면 파라미터로
    path.erase(path.begin(), path.begin() + static_cast<std::ptrdiff_t>(progress));
    const Pose2& last_pose = path.back();
    const double dist_to_goal = std::hypot(last_pose.x - pose.x, last_pose.y - pose.y);
    const double yaw_error = wrap_angle(last_pose.yaw - pose.yaw);
    // 고도 (드론): 꺼져 있으면 (max_vel_z 0) 높이는 늘 맞은 것으로 본다 — 지상 로봇은 예전 그대로
    const bool altitude = max_vel_z_.value() > 0.0;
    const auto climb = [&](double error) {
      return altitude ? std::clamp(altitude_gain_.value() * error, -max_vel_z_.value(), max_vel_z_.value()) : 0.0;
    };
    const double goal_z_error = altitude ? last_pose.z - pose.z : 0.0;
    const bool z_reached = std::abs(goal_z_error) <= z_goal_tolerance_.value();
    // 한 번 닿으면 기억한다: 제자리에서 도는 동안 위치 추정이 흔들려 허용 거리를 벗어나면 "목표로 향하기" 와 번갈아 좌우로 흔들었다
    // 남은 경로도 짧아야: 웨이포인트에서 되돌아오는 경로는 가는 길에 끝점 옆을 지나 (끝점이 그 길 위) 첫 웨이포인트 전에 "도착" 했다
    if (dist_to_goal <= xy_goal_tolerance_.value() && path_length(path) <= 2.0 * xy_goal_tolerance_.value()) xy_reached_ = original.back();
    if (xy_reached_ && std::abs(yaw_error) <= yaw_goal_tolerance_.value() && z_reached) {
      stop();
      result.error_code = srf_nav::FollowPathResult::NONE;
      return result;
    }
    if (xy_reached_) {  // 남은 것: 끝 방향 (yaw) · 높이
      if (!progress_checker_.check(pose, now())) {
        return fail(srf_nav::FollowPathResult::FAILED_TO_MAKE_PROGRESS,
                    std::to_string(progress_checker_.movement_time_allowance.value()) +
                        "초 동안 움직이지 못했다");
      }
      ++rotations;
      const double w = std::max(-final_rotation_speed_.value(),
                                std::min(final_rotation_speed_.value(),
                                         final_rotation_gain_.value() * yaw_error));
      publish_command(Velocity{0.0, w, 0.0, climb(goal_z_error)}, controller->local_plan(), dist_to_goal, frame, handle, tick);
      ++tick;
      continue;
    }
    if (!progress_checker_.check(pose, now())) {
      return fail(srf_nav::FollowPathResult::FAILED_TO_MAKE_PROGRESS,
                  std::to_string(progress_checker_.movement_time_allowance.value()) +
                      "초 동안 움직이지 못했다");
    }
    double z_error = 0.0;
    if (altitude) {  // altitude_lookahead_dist 앞 (3D 거리) 경로 점의 높이를 따라간다 — 제자리 오르내림 마디도 앞을 본다
      std::size_t nearest = 0;
      double nearest_distance = std::numeric_limits<double>::infinity();
      for (std::size_t index = 0; index < path.size(); ++index) {
        const double d = std::hypot(path[index].x - pose.x, path[index].y - pose.y, path[index].z - pose.z);
        if (d < nearest_distance) {
          nearest_distance = d;
          nearest = index;
        }
      }
      double target_z = path.back().z;
      for (std::size_t index = nearest; index < path.size(); ++index) {
        if (std::hypot(path[index].x - pose.x, path[index].y - pose.y, path[index].z - pose.z) >= altitude_lookahead_dist_.value()) {
          target_z = path[index].z;
          break;
        }
      }
      z_error = target_z - pose.z;
      if (std::abs(z_error) > z_goal_tolerance_.value()) {  // 높이가 많이 다르면 앞으로 가지 않고 먼저 오르내린다
        publish_command(Velocity{0.0, 0.0, 0.0, climb(z_error)}, controller->local_plan(), dist_to_goal, frame, handle, tick);
        last_valid_cmd_time_ = now();
        ++tick;
        continue;
      }
    }
    Velocity velocity;
    {
      std::lock_guard<std::mutex> lock(velocity_mutex_);
      velocity = velocity_;
    }
    Velocity command;
    try {
      command = controller->compute_velocity_commands(pose, velocity, path, *costmap, period);
      ++computed;
      last_valid_cmd_time_ = now();
    } catch (const ControllerError& error) {
      // nav2 failure_tolerance: 이만큼은 서서 (속도 0) 다음 costmap 으로 다시 해 본다. 0 = 바로 실패, -1 = 끝없이
      const double tolerance = failure_tolerance_.value();
      if (tolerance == 0.0 || error.code != srf_nav::FollowPathResult::NO_VALID_CONTROL) return fail(error.code, error.what());
      if (tolerance > 0.0 && now() - last_valid_cmd_time_ > tolerance) return fail(srf_nav::FollowPathResult::PATIENCE_EXCEEDED, error.what());
      if (now() - refused_at >= 1.0) refused_at = now(), logger().warn("서서 다시 해 본다: %s", error.what());
      stop();
      continue;
    }
    if (dist_to_goal < 0.6 && command.linear > 0.0) {
      const double scale = std::max(0.2, dist_to_goal / 0.6);
      command.linear *= scale;
      command.angular *= scale;
      command.linear_y *= scale;
    }
    command.linear_z = climb(z_error);
    publish_command(command, controller->local_plan(), dist_to_goal, frame, handle, tick);
    ++tick;
  }
}

void ControllerServerNode::publish_command(
    Velocity command, const std::vector<Pose2>& local_plan, double distance,
    const std::string& frame,
    srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle,
    std::int64_t tick) {
  const double period = 1.0 / controller_frequency_.value();
  double linear = command.linear;
  double angular = command.angular;
  double lateral = command.linear_y;  // 옆 (holonomic): 앞과 같은 속도 제한 · 가속 한계
  // 속도 제한 (0 = 없음). percentage면 계산된 속도의 %로 줄인다.
  if (const double limit = speed_limit_.load(); limit > 0.0) {
    if (speed_limit_percentage_.load()) {
      linear *= std::min(1.0, limit / 100.0);
      lateral *= std::min(1.0, limit / 100.0);
    } else {
      linear = std::clamp(linear, -limit, limit);
      lateral = std::clamp(lateral, -limit, limit);
    }
  }
  const double max_dv = max_linear_accel_.value() * period;
  const double max_dw = max_angular_accel_.value() * period;
  if (max_dv > 0.0) {
    linear = std::max(last_command_.linear - max_dv, std::min(last_command_.linear + max_dv, linear));
    lateral = std::max(last_command_.linear_y - max_dv, std::min(last_command_.linear_y + max_dv, lateral));
  }
  if (max_dw > 0.0) {
    angular =
        std::max(last_command_.angular - max_dw, std::min(last_command_.angular + max_dw, angular));
  }
  last_command_ = Velocity{linear, angular, lateral, command.linear_z};
  srf_engine::msgs::Twist twist;
  twist.linear.x = linear;
  twist.linear.y = lateral;
  twist.linear.z = command.linear_z;
  twist.angular.z = angular;
  publish(cmd_vel_topic_.value(), std::move(twist), srf_engine::QOS_CMD_VEL);
  const double stamp = now();
  if (tick % 2 == 0 && publishes(local_plan_topic_.value())) {
    srf_engine::msgs::Path path;
    path.header = srf_engine::msgs::Header{stamp, frame};
    path.poses.reserve(local_plan.size());
    for (const auto& point : local_plan) {
      srf_engine::msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = {point.x, point.y, point.z};
      pose.pose.orientation = srf_engine::math::from_yaw(point.yaw);
      path.poses.push_back(std::move(pose));
    }
    publish(local_plan_topic_.value(), std::move(path), srf_engine::QOS_DEFAULT);
  }
  if (handle && tick % 4 == 0) {
    srf_nav::FollowPathFeedback feedback;
    feedback.distance_to_goal = distance;
    feedback.speed = linear;
    handle->publish_feedback(feedback);
  }
}

}  // namespace srf_nav
