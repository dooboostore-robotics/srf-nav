#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n.hpp"

#include "srf_nav/costmap/costmap.hpp"
#include "srf_nav/planners/global_planner.hpp"

namespace srf_nav {

struct Velocity {
  double linear = 0.0;    // 앞 (linear.x)
  double angular = 0.0;   // yaw (angular.z)
  double linear_y = 0.0;  // 옆 (holonomic · 드론). 차동 구동 · 기본 설정은 0
  double linear_z = 0.0;  // 위아래 (드론). controller_server 가 경로 높이로 채운다 (max_vel_z)
};

class ControllerError : public std::runtime_error {
 public:
  ControllerError(int error_code, std::string message) : std::runtime_error(std::move(message)), code(error_code) {}
  int code = srf_nav::FollowPathResult::UNKNOWN;
};

inline double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

// 지나온 경로 자르기 (nav2 의 max_robot_pose_search_dist): from 부터 경로 길이 window [m] 안에서 가장 가까운 점 (같으면 앞의 것).
//   늘 from 이상 — 웨이포인트에서 되돌아오는 경로 (꺾임) 의 다른 쪽을 잡았다 놓았다 하며 제자리에서 흔들리지 않게
inline std::size_t advance_along_path_once(const Pose2& pose, const std::vector<Pose2>& path, std::size_t from, double window) {
  std::size_t best = from;
  double best_distance = std::numeric_limits<double>::infinity();
  double along = 0.0;
  for (std::size_t index = from; index < path.size(); ++index) {
    if (index > from) along += std::hypot(path[index].x - path[index - 1].x, path[index].y - path[index - 1].y);
    if (along > window) break;
    const double distance = std::hypot(path[index].x - pose.x, path[index].y - pose.y);
    if (distance < best_distance) {
      best_distance = distance;
      best = index;
    }
  }
  return best;
}

// 창 끝이 가장 가까우면 로봇이 더 앞에 있다: 멈출 때까지 다시 찾는다 (경로 중간에서 시작해도 한 번에 따라잡는다)
inline std::size_t advance_along_path(const Pose2& pose, const std::vector<Pose2>& path, std::size_t from, double window) {
  for (std::size_t next = advance_along_path_once(pose, path, from, window); next != from; next = advance_along_path_once(pose, path, from, window)) from = next;
  return from;
}

// 경로에서 로봇에 가장 가까운 점: 앞 1 m (경로 길이) 안에서만 — controller_server 가 지나온 곳을 잘라 넘기므로 앞이 로봇 자리다.
//   전체에서 찾으면 웨이포인트에서 되돌아오는 쪽을 잡아 웨이포인트 앞에서 돌아섰다
inline std::size_t closest_index(const Pose2& pose, const std::vector<Pose2>& path) { return advance_along_path(pose, path, 0, 1.0); }

inline double path_length(const std::vector<Pose2>& path) {
  double length = 0.0;
  for (std::size_t index = 1; index < path.size(); ++index) length += std::hypot(path[index].x - path[index - 1].x, path[index].y - path[index - 1].y);
  return length;
}

inline std::pair<double, double> to_robot(const Pose2& pose, double x, double y) {
  const double dx = x - pose.x;
  const double dy = y - pose.y;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {c * dx + s * dy, -s * dx + c * dy};
}

inline bool blocked(const Costmap& costmap, double x, double y) {
  return costmap.cost_at(x, y) >= INSCRIBED_INFLATED_OBSTACLE;
}

// 자취의 한 자세 point 에서 부딪히나 (nav2 controller 들의 inCollision 흉내). start = 지금 로봇 자세.
//   footprint 가 있으면 그 자세(yaw 포함)의 몸 다각형 테두리 칸이 LETHAL 이상이면 충돌 — 제자리 회전도 돌린 yaw 로 본다.
//   없으면 (robot_radius) 중심 칸이 INSCRIBED 이상이면 충돌, 다만 지금 자리에서 0.1 m 안은 보지 않는다 (예전 그대로).
//   costmap 에 높이 층 (voxels) 이 있으면 point.z 높이의 층에서 본다 (드론). 없으면 2D 그대로.
inline bool in_collision(const Costmap& costmap, const Pose2& point, const Pose2& start) {
  if (!costmap.footprint.empty()) {
    return costmap.footprint_cost(point.x, point.y, point.yaw, point.z) >= LETHAL_OBSTACLE;
  }
  return std::hypot(point.x - start.x, point.y - start.y) > 0.1 &&
         costmap.cost_at(point.x, point.y, point.z) >= INSCRIBED_INFLATED_OBSTACLE;
}

inline double distance_to_path(double x, double y, const std::vector<Pose2>& path) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& point : path) {
    best = std::min(best, std::hypot(x - point.x, y - point.y));
  }
  return best;
}

// lateral: 옆 속도 (holonomic, 몸 y 축). 높이는 pose.z 그대로 (위아래는 controller_server 가 따로 낸다).
inline std::vector<Pose2> simulate(const Pose2& pose, double linear, double angular, double seconds,
                                   double step, double lateral = 0.0) {
  std::vector<Pose2> points;
  const int count = std::max(1, static_cast<int>(std::lround(seconds / step)));
  double x = pose.x;
  double y = pose.y;
  double yaw = pose.yaw;
  for (int index = 0; index < count; ++index) {
    x += linear * std::cos(yaw) * step;
    y += linear * std::sin(yaw) * step;
    if (lateral != 0.0) {
      x -= lateral * std::sin(yaw) * step;
      y += lateral * std::cos(yaw) * step;
    }
    yaw += angular * step;
    points.push_back(Pose2{x, y, yaw, pose.z});
  }
  return points;
}

class ControllerRegistry;

class NavControllerPlugin {
 public:
  virtual ~NavControllerPlugin() = default;
  // pluginlib 대신 정적 registry를 쓰므로, primary controller를 만드는 플러그인
  // (rotation shim)이 서버의 registry를 볼 수 있게 넘긴다.
  void set_registry(const ControllerRegistry* registry) { registry_ = registry; }
  // nav2_core::Controller::configure(parent, ...)와 같이 '서버'가 아니라 parent Node를 받는다.
  // ControllerServerNode는 자기 자신(*this)을 Node&로 넘긴다 (복사/슬라이싱 없음).
  virtual void configure(srf_engine::Node& node, const std::string& name) {
    node_ = &node;
    name_ = name;
    local_plan_.clear();
  }
  virtual Velocity compute_velocity_commands(const Pose2& pose, const Velocity& velocity,
                                             const std::vector<Pose2>& path, const Costmap& costmap,
                                             double dt) = 0;
  [[nodiscard]] const std::vector<Pose2>& local_plan() const { return local_plan_; }
  [[nodiscard]] virtual std::string type() const = 0;
  // 사람이 읽는 한 줄 (list_plugins 서비스 · viz). 기본은 type() — 바깥 플러그인 (default-ws rl_nav) 이 안 덮어도 빌드된다
  [[nodiscard]] virtual std::string description() const { return type(); }

 protected:
  srf_engine::Node* node_ = nullptr;
  std::string name_;
  std::vector<Pose2> local_plan_;
  const ControllerRegistry* registry_ = nullptr;
};

using ControllerFactory = std::function<std::unique_ptr<NavControllerPlugin>()>;

class ControllerRegistry {
 public:
  void add(const std::string& name, ControllerFactory factory) { factories_[name] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<NavControllerPlugin> create(const std::string& name) const {
    auto it = factories_.find(name);
    return it == factories_.end() ? nullptr : it->second();
  }
  [[nodiscard]] bool contains(const std::string& name) const { return factories_.count(name) != 0; }
  [[nodiscard]] std::vector<std::string> names() const {
    std::vector<std::string> result;
    for (const auto& [name, factory] : factories_) {
      (void)factory;
      result.push_back(name);
    }
    return result;
  }

 private:
  std::map<std::string, ControllerFactory> factories_;
};

ControllerRegistry builtin_controllers();

// 서버 없이 플러그인만 직접 만들 때 쓰는 기본 registry (테스트/단독 사용).
inline const ControllerRegistry& builtin_controller_registry() {
  static const ControllerRegistry registry = builtin_controllers();
  return registry;
}

}  // namespace srf_nav
