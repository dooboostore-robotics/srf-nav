#include "srf_nav/nodes/collision_monitor_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/qos.hpp"

namespace srf_nav {

namespace {

std::pair<std::vector<double>, std::vector<double>> default_polygon(const std::string& name) {
  if (name == "PolygonStop") {
    return {{0.3, 0.15, 0.3, -0.15, 0.0, -0.15, 0.0, 0.15}, {}};
  }
  if (name == "PolygonSlow") {
    return {{0.5, 0.2, 0.5, -0.2, 0.0, -0.2, 0.0, 0.2}, {}};
  }
  return {{}, {}};
}

bool valid_polygon_points(const std::vector<double>& points) {
  return points.size() >= 6 && points.size() % 2 == 0;
}

CollisionMonitorNode::Action parse_action(const std::string& action) {
  if (action == "slowdown") {
    return CollisionMonitorNode::Action::Slowdown;
  }
  if (action == "limit") {
    return CollisionMonitorNode::Action::Limit;
  }
  if (action == "approach") {
    return CollisionMonitorNode::Action::Approach;
  }
  return CollisionMonitorNode::Action::Stop;
}

}  // namespace

bool CollisionMonitorNode::Polygon::contains(double x, double y) const {
  if (type == "circle") {
    return std::hypot(x, y) <= radius;
  }
  bool hit = false;
  if (points.size() < 3) {
    return false;
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& [x1, y1] = points[i];
    const auto& [x2, y2] = points[(i + 1) % points.size()];
    if ((y1 > y) != (y2 > y) && x < x1 + (y - y1) * (x2 - x1) / (y2 - y1)) {
      hit = !hit;
    }
  }
  return hit;
}

bool CollisionMonitorNode::Polygon::hits(const std::vector<std::pair<double, double>>& points) const {
  std::int64_t count = 0;
  for (const auto& [x, y] : points) {
    if (contains(x, y)) {
      ++count;
    }
  }
  return count >= min_points;
}

std::pair<double, double> CollisionMonitorNode::Polygon::apply(
    double linear, double angular, const std::vector<std::pair<double, double>>& points) const {
  if (!hits(points)) {
    return {linear, angular};
  }
  if (action == Action::Stop) {
    return {0.0, 0.0};
  }
  if (action == Action::Slowdown) {
    return {linear * slowdown_ratio, angular * slowdown_ratio};
  }
  if (action == Action::Limit) {
    return {std::clamp(linear, -linear_limit, linear_limit),
            std::clamp(angular, -angular_limit, angular_limit)};
  }
  return {linear * slowdown_ratio, angular * slowdown_ratio};  // approach: 최소 감속으로 처리
}

bool CollisionMonitorNode::VelocityPolygonParams::in_range(const srf_engine::msgs::Twist& command, bool holonomic) const {
  const auto within = [](double value, double low, double high) { return value >= low && value <= high; };
  const double x = command.linear.x, y = command.linear.y;
  if (!within(command.angular.z, theta_min.value(), theta_max.value()) || !within(holonomic ? std::hypot(x, y) : x, linear_min.value(), linear_max.value())) return false;
  if (!holonomic) return true;
  const double direction = std::atan2(y, x), start = direction_start_angle.value(), end = direction_end_angle.value();
  return start <= end ? within(direction, start, end) : direction >= start || direction <= end;  // 뒤쪽은 ±π 를 넘어 간다
}

CollisionMonitorNode::Polygon CollisionMonitorNode::PolygonParams::snapshot(const srf_engine::msgs::Twist& command) const {
  Polygon polygon;
  polygon.name = name;
  polygon.type = type.value();
  auto values = points.value();
  if (by_velocity) {
    const auto found = std::find_if(velocity_polygons.begin(), velocity_polygons.end(), [&](const auto& one) { return one.in_range(command, holonomic); });
    values = found != velocity_polygons.end() ? found->points.value() : std::vector<double>{};
    polygon.by_velocity = true, polygon.covered = !values.empty();
  }
  for (std::size_t i = 0; i + 1 < values.size(); i += 2) {
    polygon.points.emplace_back(values[i], values[i + 1]);
  }
  polygon.radius = radius.value();
  polygon.action = parse_action(action_type.value());
  polygon.min_points = min_points.value();
  polygon.slowdown_ratio = slowdown_ratio.value();
  polygon.linear_limit = linear_limit.value();
  polygon.angular_limit = angular_limit.value();
  polygon.enabled = enabled.value();
  return polygon;
}

CollisionMonitorNode::CollisionMonitorNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      base_frame_id_(declare_parameter<std::string>("base_frame_id", "base_footprint")),
      cmd_vel_in_topic_(declare_parameter<std::string>("cmd_vel_in_topic", "cmd_vel_mux", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      cmd_vel_out_topic_(declare_parameter<std::string>("cmd_vel_out_topic", "cmd_vel")),
      teleop_topic_(declare_parameter<std::string>("teleop_topic", "cmd_vel_teleop", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      status_topic_(declare_parameter<std::string>("status_topic", "collision_status")),
      source_timeout_(declare_parameter<double>("source_timeout", 2.0, [](double value) { return value > 0.0; })),
      teleop_timeout_(declare_parameter<double>("teleop_timeout", 0.5, [](double value) { return value > 0.0; })),
      max_observation_range_(
          declare_parameter<double>("max_observation_range", 1.5, [](double value) { return value > 0.0; })),
      reverse_escape_ratio_(declare_parameter<double>("reverse_escape_ratio", 0.3,
                                                     [](double value) { return value >= 0.0 && value <= 1.0; })),
      rotation_clearance_(
          declare_parameter<double>("rotation_clearance", 0.22, [](double value) { return value >= 0.0; })),
      rotation_escape_ratio_(declare_parameter<double>("rotation_escape_ratio", 0.5,
                                                      [](double value) { return value >= 0.0 && value <= 1.0; })),
      slowdown_rotation_(declare_parameter<bool>("slowdown_rotation", true)),
      enabled_(declare_parameter<bool>(
          "enabled", true, nullptr,
          [this](const bool& value) { on_enabled(value); })),
      ignore_collision_during_teleop_(declare_parameter<bool>("ignore_collision_during_teleop", false)),
      ignore_topics_(declare_parameter<std::vector<std::string>>("ignore_topics", std::vector<std::string>{}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      polygon_names_(declare_parameter<std::vector<std::string>>("polygons",
                                                                 std::vector<std::string>{"PolygonStop", "PolygonSlow"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      observation_sources_(declare_parameter<std::vector<std::string>>("observation_sources",
                                                                       std::vector<std::string>{"scan"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})) {
  switch_topic(cmd_vel_out_topic_.value(), {.parameter = "enable_cmd_vel", .warning = "the wheels get no commands and the robot stands (to turn the collision check off, use enabled)"});
  switch_topic(status_topic_.value(), {.parameter = "enable_collision_status"});
  for (const auto& polygon_name : polygon_names_.value()) {
    const auto [default_points, unused] = default_polygon(polygon_name);
    (void)unused;
    const bool polygon_type = polygon_name == "PolygonStop" || polygon_name == "PolygonSlow";
    PolygonParams polygon;
    polygon.name = polygon_name;
    const auto kind = std::make_shared<std::string>();
    polygon.type = declare_parameter<std::string>(
        polygon_name + ".type", polygon_type ? "polygon" : "circle",
        [kind](const std::string& value) {
          if (!kind->empty() && (*kind == "velocity_polygon" || value == "velocity_polygon")) return value == *kind;  // 하위 다각형은 켤 때 선언한다
          return value == "polygon" || value == "circle" || value == "velocity_polygon";
        });
    *kind = polygon.type.value();
    polygon.by_velocity = *kind == "velocity_polygon";
    const std::vector<double> fallback = polygon_type ? default_points : std::vector<double>{};
    polygon.points = declare_parameter<std::vector<double>>(
        polygon_name + ".points", fallback,
        [](const std::vector<double>& value) { return value.empty() || valid_polygon_points(value); });
    polygon.radius = declare_parameter<double>(polygon_name + ".radius", 0.3,
                                               [](double value) { return value > 0.0; });
    const std::string default_action = polygon_type ? (polygon_name == "PolygonStop" ? "stop" : "slowdown")
                                                    : "stop";
    polygon.action_type = declare_parameter<std::string>(
        polygon_name + ".action_type", default_action,
        [](const std::string& value) {
          return value == "stop" || value == "slowdown" || value == "limit" || value == "approach";
        });
    polygon.min_points = declare_parameter<std::int64_t>(
        polygon_name + ".min_points", 4, [](std::int64_t value) { return value > 0; });
    polygon.slowdown_ratio = declare_parameter<double>(
        polygon_name + ".slowdown_ratio", 0.3, [](double value) { return value >= 0.0 && value <= 1.0; });
    polygon.linear_limit = declare_parameter<double>(
        polygon_name + ".linear_limit", 0.1, [](double value) { return value >= 0.0; });
    polygon.angular_limit = declare_parameter<double>(
        polygon_name + ".angular_limit", 0.5, [](double value) { return value >= 0.0; });
    polygon.enabled = declare_parameter<bool>(polygon_name + ".enabled", true);
    if (polygon.by_velocity) {
      const srf_engine::msgs::rcl_interfaces::ParameterDescriptor fixed{.read_only = true};
      polygon.holonomic = declare_parameter<bool>(polygon_name + ".holonomic", false, fixed).value();
      const auto names = declare_parameter<std::vector<std::string>>(polygon_name + ".velocity_polygons", std::vector<std::string>{}, fixed).value();
      if (names.empty()) throw std::invalid_argument("collision_monitor: " + polygon_name + ".velocity_polygons is missing (type: velocity_polygon)");
      for (const auto& one : names) polygon.velocity_polygons.push_back(declare_velocity_polygon(polygon_name + "." + one, polygon.holonomic));
    }
    polygons_.push_back(std::move(polygon));
  }

  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  for (const auto& source : observation_sources_.value()) {
    const auto topic = declare_parameter<std::string>(source + ".topic", source, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
    scan_subscriptions_.push_back(
        subscribe<srf_engine::msgs::LaserScan>(topic.value(),
                                   [this, source](const srf_engine::msgs::LaserScan& scan) { on_scan(source, scan); },
                                   srf_engine::QOS_SENSOR_DATA));
  }
  command_subscription_ = subscribe<srf_engine::msgs::Twist>(
      cmd_vel_in_topic_.value(), [this](const srf_engine::msgs::Twist& twist) { on_cmd_vel(twist); }, srf_engine::QOS_COMMAND);
  teleop_subscription_ = subscribe<srf_engine::msgs::Twist>(
      teleop_topic_.value(), [this](const srf_engine::msgs::Twist& twist) { on_teleop(twist); }, srf_engine::QOS_COMMAND);
  for (const auto& topic : ignore_topics_.value()) {
    ignore_subscriptions_.push_back(
        subscribe<srf_engine::msgs::Twist>(topic, [this](const srf_engine::msgs::Twist& twist) { on_teleop(twist); }, srf_engine::QOS_COMMAND));
  }
  publish_status();
  logger().info("CollisionMonitor: in=%s out=%s base=%s polygons=%zu enabled=%s",
                cmd_vel_in_topic_.value().c_str(), cmd_vel_out_topic_.value().c_str(),
                base_frame_id_.value().c_str(), polygons_.size(), enabled_.value() ? "true" : "false");
}

CollisionMonitorNode::VelocityPolygonParams CollisionMonitorNode::declare_velocity_polygon(const std::string& name, bool holonomic) {
  VelocityPolygonParams out;
  out.points = declare_parameter<std::vector<double>>(name + ".points", std::vector<double>{}, [](const std::vector<double>& value) { return value.empty() || valid_polygon_points(value); });
  if (out.points.value().empty()) throw std::invalid_argument("collision_monitor: " + name + ".points is missing");
  const auto required = [&](const char* key) {  // nav2 처럼 기본값이 없다
    auto parameter = declare_parameter<double>(name + key, std::numeric_limits<double>::quiet_NaN());
    if (std::isnan(parameter.value())) throw std::invalid_argument("collision_monitor: " + name + key + " is missing");
    return parameter;
  };
  out.linear_min = required(".linear_min"), out.linear_max = required(".linear_max");
  out.theta_min = required(".theta_min"), out.theta_max = required(".theta_max");
  if (holonomic) {
    out.direction_start_angle = declare_parameter<double>(name + ".direction_start_angle", -srf_engine::math::kPi);
    out.direction_end_angle = declare_parameter<double>(name + ".direction_end_angle", srf_engine::math::kPi);
  }
  return out;
}

void CollisionMonitorNode::on_scan(const std::string& source, const srf_engine::msgs::LaserScan& scan) {
  if (!enabled_.value()) {
    return;
  }
  srf_engine::msgs::TransformStamped transform;
  try {
    transform = buffer_.lookup_transform(base_frame_id_.value(), scan.header.frame_id);
  } catch (const srf_tf::TransformException&) {
    return;
  }
  const double yaw = srf_engine::math::yaw_of(transform.transform.rotation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double min_range = std::max<double>(scan.range_min, 0.0);
  const double max_range = std::min<double>(scan.range_max, max_observation_range_.value());
  std::vector<std::pair<double, double>> points;
  points.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(range) || range < min_range || range > max_range) {
      continue;
    }
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double px = range * std::cos(angle);
    const double py = range * std::sin(angle);
    points.emplace_back(transform.transform.translation.x + c * px - s * py,
                        transform.transform.translation.y + s * px + c * py);
  }
  const double stamp = scan.header.stamp > 0.0 ? scan.header.stamp : now();
  std::lock_guard<std::mutex> lock(mutex_);
  observations_[source] = Observation{stamp, std::move(points)};
}

std::pair<double, double> CollisionMonitorNode::check(const srf_engine::msgs::Twist& command, double linear, double angular, double heading) {
  const double current = now();
  std::map<std::string, Observation> observations;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    observations = observations_;
  }
  if (observations.size() < observation_sources_.value().size()) {
    state_ = "no fresh observation: stop";
    return {0.0, 0.0};
  }
  for (const auto& [source, observation] : observations) {
    (void)source;
    if (current - observation.stamp > source_timeout_.value()) {
      state_ = "no fresh observation: stop";
      return {0.0, 0.0};
    }
  }
  std::vector<std::pair<double, double>> points;
  for (const auto& [source, observation] : observations) {
    (void)source;
    points.insert(points.end(), observation.points.begin(), observation.points.end());
  }
  const auto seen = points;  // 돌리기 전 (몸 기준): velocity_polygon 이 본다
  if (heading != 0.0) {
    // shortcut: 다각형은 그대로 두고 점만 돌린다 — 원에 가까운 다각형이면 맞고, 길쭉하면 근사. 정확히 하려면 다각형 쪽에 vy 를 넣어 굴린다 (nav2)
    const double c = std::cos(-heading);
    const double s = std::sin(-heading);
    for (auto& [x, y] : points) {
      const double rx = c * x - s * y;
      y = s * x + c * y;
      x = rx;
    }
  }

  std::pair<double, double> best{linear, angular};
  state_.clear();
  for (const auto& params : polygons_) {
    const Polygon polygon = params.snapshot(command);
    if (!polygon.enabled) {
      continue;
    }
    std::pair<double, double> result = !polygon.covered ? std::pair{0.0, 0.0} : polygon.apply(linear, angular, polygon.by_velocity ? seen : points);
    // 제자리 회전은 앞으로 박는 움직임이 아니다: slowdown_rotation=false 면 감속 다각형이 회전은 줄이지 않는다 (몸 둘레 여유는 아래 정지 다각형 탈출이 본다)
    if (!polygon.by_velocity && !slowdown_rotation_.value() && polygon.action == Action::Slowdown && std::abs(linear) < 1e-6) result.second = angular;
    bool front = false;
    for (const auto& [x, y] : polygon.points) {
      (void)y;
      if (x > 0.0) {
        front = true;
        break;
      }
    }
    // velocity_polygon 은 그 움직임이 쓸 자리만 본다: 벗어나는 움직임은 다른 하위 다각형이 맡으니 예외를 두지 않는다 (nav2 도 없다)
    if (!polygon.by_velocity && polygon.action == Action::Stop && result.first == 0.0 && result.second == 0.0) {
      if (linear < 0.0 && front) {
        result = {linear * reverse_escape_ratio_.value(), angular * reverse_escape_ratio_.value()};
      } else if (std::abs(linear) < 1e-6 && angular != 0.0) {
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& [x, y] : points) {
          nearest = std::min(nearest, std::hypot(x, y));
        }
        if (nearest >= rotation_clearance_.value()) {
          result = {0.0, angular * rotation_escape_ratio_.value()};
        }
      }
    }
    if (std::abs(result.first) < std::abs(best.first) ||
        (std::abs(result.first) == std::abs(best.first) && std::abs(result.second) < std::abs(best.second))) {
      best = result;
      state_ = polygon.name + ": " + (!polygon.covered ? "velocity not covered: stop" : polygon.action == Action::Stop ? "stop" : "slowdown");
    }
  }
  return best;
}

void CollisionMonitorNode::on_cmd_vel(const srf_engine::msgs::Twist& twist) {
  if (!enabled_.value()) {
    state_ = "disabled";
    publish(cmd_vel_out_topic_.value(), twist, srf_engine::QOS_CMD_VEL);
    publish_status();
    return;
  }
  if (ignore_collision_during_teleop_.value() && now() - last_teleop_ <= teleop_timeout_.value()) {
    state_ = "teleop: collision check off";
    publish(cmd_vel_out_topic_.value(), twist, srf_engine::QOS_CMD_VEL);
    publish_status();
    return;
  }
  srf_engine::msgs::Twist output;
  if (twist.linear.y == 0.0) {
    const auto [linear, angular] = check(twist, twist.linear.x, twist.angular.z);
    output.linear.x = linear;
    output.angular.z = angular;
  } else {  // 옆으로도 가는 명령 (holonomic · 드론): 움직이는 방향을 '앞' 으로 같은 검사를 하고, 줄인 비율을 x · y 에 같이 준다
    const double speed = std::hypot(twist.linear.x, twist.linear.y);
    const auto [scaled, angular] = check(twist, speed, twist.angular.z, std::atan2(twist.linear.y, twist.linear.x));
    output.linear.x = twist.linear.x * scaled / speed;
    output.linear.y = twist.linear.y * scaled / speed;
    output.angular.z = angular;
  }
  // 위아래 (드론) 는 바닥 다각형이 판단하지 못해 그대로 넘긴다. 관측이 없어 멈출 때만 같이 멈춘다 (제자리 hover)
  output.linear.z = state_.rfind("no fresh observation", 0) == 0 ? 0.0 : twist.linear.z;
  publish(cmd_vel_out_topic_.value(), output, srf_engine::QOS_CMD_VEL);
  publish_status();
}

void CollisionMonitorNode::on_teleop(const srf_engine::msgs::Twist& twist) {
  (void)twist;
  last_teleop_ = now();
}

void CollisionMonitorNode::on_enabled(bool enabled) {
  state_ = enabled ? "" : "disabled";
  publish_status();
  logger().info("collision monitor: %s", enabled ? "enabled" : "disabled");
}

void CollisionMonitorNode::publish_status() {
  std::string text = enabled_.value() ? "enabled" : "disabled";
  if (enabled_.value() && !state_.empty()) {
    text += " | " + state_;
  }
  if (text == last_status_) {
    return;
  }
  last_status_ = text;
  publish(status_topic_.value(), srf_engine::msgs::String{text}, srf_engine::QOS_LATCHED);
}

}  // namespace srf_nav
