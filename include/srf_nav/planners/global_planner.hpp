#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"

#include "srf_nav/costmap/costmap.hpp"

namespace srf_nav {

struct Pose2 {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double z = 0.0;  // 높이 (드론). 지상 로봇은 0 — 2D 계산은 보지 않는다
};

using Cell = std::pair<int, int>;

struct Neighbor {
  int dx = 0;
  int dy = 0;
  double length = 1.0;
};

inline constexpr std::array<Neighbor, 8> kNeighbors{{
    {1, 0, 1.0}, {-1, 0, 1.0}, {0, 1, 1.0}, {0, -1, 1.0},
    {1, 1, 1.4142135623730951}, {1, -1, 1.4142135623730951},
    {-1, 1, 1.4142135623730951}, {-1, -1, 1.4142135623730951},
}};

struct QueueEntry {
  double priority = 0.0;
  double cost = 0.0;
  Cell cell;
  bool operator>(const QueueEntry& other) const { return priority > other.priority; }
};

class PlannerError : public std::runtime_error {
 public:
  PlannerError(int error_code, std::string message) : std::runtime_error(std::move(message)), code(error_code) {}
  int code = srf_nav::ComputePathToPoseResult::UNKNOWN;
};

bool passable(int cost, bool allow_unknown);

std::pair<Cell, Cell> endpoints(const Costmap& costmap, const Pose2& start, const Pose2& goal, double tolerance,
                                bool allow_unknown);

std::function<bool(int, int)> make_passable(const Costmap& costmap, Cell start, bool allow_unknown);

double step_cost(const Costmap& costmap, Cell cell, double neutral_cost, double cost_factor);

std::vector<std::pair<double, double>> to_world(const Costmap& costmap, const std::vector<Cell>& cells);

std::vector<Cell> walk_back(const std::map<Cell, Cell>& parents, Cell end);

std::vector<Cell> line_cells_bresenham(Cell a, Cell b);

std::vector<std::pair<double, double>> densify(const Costmap& costmap, const std::vector<Cell>& corners);

// 2D 경로에 높이를 붙인다: 시작 높이에서 목표 높이까지 xy 길이에 비례해 잇는다 (지상 로봇은 0 → 0).
std::vector<srf_engine::msgs::Point> with_altitude(const std::vector<std::pair<double, double>>& points, double start_z,
                                                   double goal_z);

// 3D 격자 탐색 (costmap.voxels, 26 이웃). 칸 비용 = base + weight * cost / 252, 휴리스틱 = base * 남은 거리 (heuristic 일 때).
//   any_angle 이면 Theta* (조상에서 바로 보이면 잇는다). 시작 · 목표 처리 (지도 밖 · 벽 · tolerance) 는 2D endpoints 와 같다.
struct VoxelSearch {
  double tolerance = 0.5;
  bool allow_unknown = true;
  bool any_angle = false;
  bool heuristic = true;
  double base = 1.0;
  double weight = 2.0;
  std::int64_t max_iterations = 10'000'000;
};
std::vector<srf_engine::msgs::Point> plan_voxels(const Costmap& costmap, const Pose2& start, const Pose2& goal,
                                                 const VoxelSearch& options);

class NavPlannerPlugin {
 public:
  virtual ~NavPlannerPlugin() = default;
  virtual void configure(srf_engine::Node& node, const std::string& name);
  virtual std::vector<std::pair<double, double>> create_plan(const Costmap& costmap, const Pose2& start,
                                                              const Pose2& goal) = 0;
  // 높이까지 있는 경로 (planner_server 가 부른다). 기본: create_plan 의 2D 경로 + with_altitude.
  //   costmap 에 높이 층 (voxels) 이 있으면 3D 로 찾는 플래너 (Navfn · Smac2D · ThetaStar) 가 덮어쓴다.
  virtual std::vector<srf_engine::msgs::Point> create_plan_3d(const Costmap& costmap, const Pose2& start, const Pose2& goal) {
    return with_altitude(create_plan(costmap, start, goal), start.z, goal.z);
  }
  [[nodiscard]] virtual std::string type() const = 0;
  // 사람이 읽는 한 줄 (list_plugins 서비스 · viz). 기본은 type() — 바깥 플러그인 (default-ws rl_nav) 이 안 덮어도 빌드된다
  [[nodiscard]] virtual std::string description() const { return type(); }

 protected:
  srf_engine::Node* node_ = nullptr;
  std::string name_;
};

using PlannerFactory = std::function<std::unique_ptr<NavPlannerPlugin>()>;

class PlannerRegistry {
 public:
  void add(const std::string& name, PlannerFactory factory);
  [[nodiscard]] std::unique_ptr<NavPlannerPlugin> create(const std::string& name) const;
  [[nodiscard]] bool contains(const std::string& name) const;
  [[nodiscard]] std::vector<std::string> names() const;

 private:
  std::map<std::string, PlannerFactory> factories_;
};

}  // namespace srf_nav
