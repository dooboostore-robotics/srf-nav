#include "srf_nav/planners/global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <queue>
#include <unordered_map>

namespace srf_nav {

bool passable(int cost, bool allow_unknown) {
  return cost < INSCRIBED_INFLATED_OBSTACLE || (cost == NO_INFORMATION && allow_unknown);
}

std::pair<Cell, Cell> endpoints(const Costmap& costmap, const Pose2& start, const Pose2& goal, double tolerance,
                                bool allow_unknown) {
  const auto s = costmap.world_to_map(start.x, start.y);
  const auto g = costmap.world_to_map(goal.x, goal.y);
  if (!s) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OUTSIDE_MAP, "시작이 지도 밖이다");
  }
  if (!g) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OUTSIDE_MAP, "목표가 지도 밖이다");
  }
  if (costmap.cost(s->first, s->second) == LETHAL_OBSTACLE) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OCCUPIED, "시작이 벽 안이다");
  }
  Cell goal_cell = *g;
  if (!passable(costmap.cost(goal_cell.first, goal_cell.second), allow_unknown)) {
    const int reach = static_cast<int>(tolerance / costmap.resolution);
    std::optional<std::pair<double, Cell>> best;
    for (int di = -reach; di <= reach; ++di) {
      for (int dj = -reach; dj <= reach; ++dj) {
        if (std::hypot(static_cast<double>(di), static_cast<double>(dj)) > static_cast<double>(reach)) {
          continue;
        }
        const int i = g->first + di;
        const int j = g->second + dj;
        if (i < 0 || j < 0 || i >= costmap.width || j >= costmap.height) {
          continue;
        }
        if (!passable(costmap.cost(i, j), allow_unknown)) {
          continue;
        }
        const double distance = std::hypot(static_cast<double>(di), static_cast<double>(dj));
        if (!best || distance < best->first) {
          best = std::make_pair(distance, Cell{i, j});
        }
      }
    }
    if (!best) {
      throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OCCUPIED, "목표가 벽이고 tolerance 안에 갈 곳이 없다");
    }
    goal_cell = best->second;
  }
  return {*s, goal_cell};
}

std::function<bool(int, int)> make_passable(const Costmap& costmap, Cell start, bool allow_unknown) {
  const double reach2 = std::pow(0.3 / costmap.resolution, 2.0);
  const bool stuck = !passable(costmap.cost(start.first, start.second), allow_unknown);
  return [&costmap, start, allow_unknown, reach2, stuck](int i, int j) {
    if (i < 0 || j < 0 || i >= costmap.width || j >= costmap.height) {
      return false;
    }
    const int cost = costmap.cost(i, j);
    if (passable(cost, allow_unknown)) {
      return true;
    }
    return stuck && cost != LETHAL_OBSTACLE &&
           std::pow(static_cast<double>(i - start.first), 2.0) +
                   std::pow(static_cast<double>(j - start.second), 2.0) <=
               reach2;
  };
}

double step_cost(const Costmap& costmap, Cell cell, double neutral_cost, double cost_factor) {
  const int cost = costmap.cost(cell.first, cell.second);
  return neutral_cost + cost_factor * (cost == NO_INFORMATION ? INSCRIBED_INFLATED_OBSTACLE - 1 : cost);
}

std::vector<std::pair<double, double>> to_world(const Costmap& costmap, const std::vector<Cell>& cells) {
  std::vector<std::pair<double, double>> result;
  result.reserve(cells.size());
  for (const auto& cell : cells) {
    result.push_back(costmap.map_to_world(cell.first, cell.second));
  }
  return result;
}

std::vector<Cell> walk_back(const std::map<Cell, Cell>& parents, Cell end) {
  std::vector<Cell> cells{end};
  while (true) {
    auto it = parents.find(cells.back());
    if (it == parents.end()) {
      break;
    }
    cells.push_back(it->second);
  }
  std::reverse(cells.begin(), cells.end());
  return cells;
}

std::vector<Cell> line_cells_bresenham(Cell a, Cell b) {
  int x = a.first;
  int y = a.second;
  const int x1 = b.first;
  const int y1 = b.second;
  const int dx = std::abs(x1 - x);
  const int dy = -std::abs(y1 - y);
  const int sx = x < x1 ? 1 : -1;
  const int sy = y < y1 ? 1 : -1;
  int error = dx + dy;
  std::vector<Cell> cells{{x, y}};
  while (x != x1 || y != y1) {
    const int e2 = 2 * error;
    if (e2 >= dy) {
      error += dy;
      x += sx;
    }
    if (e2 <= dx) {
      error += dx;
      y += sy;
    }
    cells.emplace_back(x, y);
  }
  return cells;
}

std::vector<std::pair<double, double>> densify(const Costmap& costmap, const std::vector<Cell>& corners) {
  if (corners.empty()) {
    return {};
  }
  std::vector<std::pair<double, double>> points{costmap.map_to_world(corners.front().first, corners.front().second)};
  for (std::size_t index = 0; index + 1 < corners.size(); ++index) {
    const auto a = costmap.map_to_world(corners[index].first, corners[index].second);
    const auto b = costmap.map_to_world(corners[index + 1].first, corners[index + 1].second);
    const int n = std::max(1, static_cast<int>(std::lround(std::hypot(b.first - a.first, b.second - a.second) / costmap.resolution)));
    for (int k = 1; k <= n; ++k) {
      points.emplace_back(a.first + (b.first - a.first) * k / n, a.second + (b.second - a.second) * k / n);
    }
  }
  return points;
}

std::vector<srf_engine::msgs::Point> with_altitude(const std::vector<std::pair<double, double>>& points, double start_z,
                                                   double goal_z) {
  double total = 0.0;
  for (std::size_t index = 1; index < points.size(); ++index) {
    total += std::hypot(points[index].first - points[index - 1].first, points[index].second - points[index - 1].second);
  }
  std::vector<srf_engine::msgs::Point> result;
  result.reserve(points.size());
  double traveled = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    if (index > 0) {
      traveled += std::hypot(points[index].first - points[index - 1].first, points[index].second - points[index - 1].second);
    }
    const double z = total > 0.0 ? start_z + (goal_z - start_z) * traveled / total : goal_z;
    result.push_back(srf_engine::msgs::Point{points[index].first, points[index].second, z});
  }
  return result;
}

std::vector<srf_engine::msgs::Point> plan_voxels(const Costmap& costmap, const Pose2& start, const Pose2& goal,
                                                 const VoxelSearch& options) {
  const int width = costmap.width;
  const int height = costmap.height;
  const int depth = costmap.z_voxels;
  const double xy = costmap.resolution;
  const double zr = costmap.z_resolution;
  const auto locate = [&](const Pose2& pose) -> std::optional<Voxel> {
    const auto cell = costmap.world_to_map(pose.x, pose.y);
    const auto k = costmap.z_to_map(pose.z);
    if (!cell || !k) {
      return std::nullopt;
    }
    return Voxel{cell->first, cell->second, *k};
  };
  const auto inside = [&](const Voxel& v) {
    return v[0] >= 0 && v[1] >= 0 && v[2] >= 0 && v[0] < width && v[1] < height && v[2] < depth;
  };
  const auto cost = [&](const Voxel& v) { return static_cast<int>(costmap.voxel_cost(v[0], v[1], v[2])); };
  const auto meters = [&](const Voxel& a, const Voxel& b) {
    const double dx = (a[0] - b[0]) * xy;
    const double dy = (a[1] - b[1]) * xy;
    const double dz = (a[2] - b[2]) * zr;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  };
  const auto key = [&](const Voxel& v) {
    return (static_cast<std::int64_t>(v[2]) * height + v[1]) * width + v[0];
  };
  const auto start_voxel = locate(start);
  if (!start_voxel) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OUTSIDE_MAP, "시작이 지도 (높이 층) 밖이다");
  }
  const auto goal_raw = locate(goal);
  if (!goal_raw) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OUTSIDE_MAP, "목표가 지도 (높이 층) 밖이다");
  }
  if (cost(*start_voxel) == LETHAL_OBSTACLE) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OCCUPIED, "시작이 벽 안이다");
  }
  // 시작이 팽창 안 (벽은 아님) 이면 0.3 m 안은 지나가게 한다 (2D make_passable 과 같다)
  const bool stuck = !passable(cost(*start_voxel), options.allow_unknown);
  const auto ok = [&](const Voxel& v) {
    if (!inside(v)) {
      return false;
    }
    const int value = cost(v);
    return passable(value, options.allow_unknown) || (stuck && value != LETHAL_OBSTACLE && meters(v, *start_voxel) <= 0.3);
  };
  Voxel goal_voxel = *goal_raw;
  if (!passable(cost(goal_voxel), options.allow_unknown)) {  // tolerance 안에서 가장 가까운 갈 수 있는 칸
    const int ri = static_cast<int>(options.tolerance / xy);
    const int rk = static_cast<int>(options.tolerance / zr);
    std::optional<std::pair<double, Voxel>> best;
    for (int di = -ri; di <= ri; ++di) {
      for (int dj = -ri; dj <= ri; ++dj) {
        for (int dk = -rk; dk <= rk; ++dk) {
          const Voxel v{goal_raw->at(0) + di, goal_raw->at(1) + dj, goal_raw->at(2) + dk};
          const double distance = meters(v, *goal_raw);
          if (distance > options.tolerance || !inside(v) || !passable(cost(v), options.allow_unknown)) {
            continue;
          }
          if (!best || distance < best->first) {
            best = std::make_pair(distance, v);
          }
        }
      }
    }
    if (!best) {
      throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OCCUPIED, "목표가 벽이고 tolerance 안에 갈 곳이 없다");
    }
    goal_voxel = best->second;
  }
  const auto travel = [&](int value) {
    return options.base + options.weight * (value == NO_INFORMATION ? INSCRIBED_INFLATED_OBSTACLE - 1 : value) / 252.0;
  };
  const auto heuristic = [&](const Voxel& v) { return options.heuristic ? options.base * meters(v, goal_voxel) : 0.0; };
  // Theta*: a 에서 b 까지 곧게 갈 수 있나 — 되면 길이 x 평균 칸 비용 (반 칸 간격으로 본다)
  const auto line = [&](const Voxel& a, const Voxel& b) -> std::optional<double> {
    if (!line_clear(a, b, ok)) {
      return std::nullopt;
    }
    const double length = meters(a, b);
    const int samples = std::max(1, static_cast<int>(std::ceil(length / (0.5 * std::min(xy, zr)))));
    double sum = 0.0;
    for (int s = 0; s <= samples; ++s) {
      const double t = static_cast<double>(s) / samples;
      const Voxel v{static_cast<int>(std::lround(a[0] + (b[0] - a[0]) * t)), static_cast<int>(std::lround(a[1] + (b[1] - a[1]) * t)),
                    static_cast<int>(std::lround(a[2] + (b[2] - a[2]) * t))};
      sum += travel(cost(v));
    }
    return length * sum / (samples + 1);
  };
  struct Entry {
    double priority;
    double cost;
    Voxel voxel;
    bool operator>(const Entry& other) const { return priority > other.priority; }
  };
  std::unordered_map<std::int64_t, double> best{{key(*start_voxel), 0.0}};
  std::unordered_map<std::int64_t, Voxel> parents;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> frontier;
  frontier.push({heuristic(*start_voxel), 0.0, *start_voxel});
  std::int64_t expanded = 0;
  while (!frontier.empty() && expanded < options.max_iterations) {
    const Entry current = frontier.top();
    frontier.pop();
    if (current.cost > best[key(current.voxel)]) {
      continue;
    }
    ++expanded;
    if (current.voxel == goal_voxel) {
      std::vector<Voxel> corners{goal_voxel};
      for (auto it = parents.find(key(goal_voxel)); it != parents.end(); it = parents.find(key(corners.back()))) {
        corners.push_back(it->second);
      }
      std::reverse(corners.begin(), corners.end());
      const auto world = [&](const Voxel& v) {
        const auto [x, y] = costmap.map_to_world(v[0], v[1]);
        return srf_engine::msgs::Point{x, y, costmap.map_to_z(v[2])};
      };
      std::vector<srf_engine::msgs::Point> points{world(corners.front())};
      for (std::size_t index = 0; index + 1 < corners.size(); ++index) {  // Theta* 의 긴 마디는 칸 간격으로 채운다
        const auto a = world(corners[index]);
        const auto b = world(corners[index + 1]);
        const int n = std::max(1, static_cast<int>(std::lround(std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z)) / xy)));
        for (int s = 1; s <= n; ++s) {
          const double t = static_cast<double>(s) / n;
          points.push_back(srf_engine::msgs::Point{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t});
        }
      }
      return points;
    }
    const auto parent = parents.find(key(current.voxel));
    for (int di = -1; di <= 1; ++di) {
      for (int dj = -1; dj <= 1; ++dj) {
        for (int dk = -1; dk <= 1; ++dk) {
          if (di == 0 && dj == 0 && dk == 0) {
            continue;
          }
          const Voxel next{current.voxel[0] + di, current.voxel[1] + dj, current.voxel[2] + dk};
          if (!line_clear(current.voxel, next, ok)) {  // 대각선은 둘레 칸도 다 갈 수 있어야 (모서리를 깎지 않는다)
            continue;
          }
          Voxel via = current.voxel;
          std::optional<double> value;
          if (options.any_angle && parent != parents.end()) {
            if (const auto through = line(parent->second, next)) {
              via = parent->second;
              value = best[key(via)] + *through;
            }
          }
          if (!value) {
            value = current.cost + meters(current.voxel, next) * travel(cost(next));
          }
          const auto it = best.find(key(next));
          if (it == best.end() || *value < it->second) {
            best[key(next)] = *value;
            parents[key(next)] = via;
            frontier.push({*value + heuristic(next), *value, next});
          }
        }
      }
    }
  }
  throw PlannerError(frontier.empty() ? srf_nav::ComputePathToPoseResult::NO_VALID_PATH : srf_nav::ComputePathToPoseResult::TIMEOUT,
                     "3D: 길이 없다");
}

void NavPlannerPlugin::configure(srf_engine::Node& node, const std::string& name) {
  node_ = &node;
  name_ = name;
}

void PlannerRegistry::add(const std::string& name, PlannerFactory factory) { factories_[name] = std::move(factory); }

std::unique_ptr<NavPlannerPlugin> PlannerRegistry::create(const std::string& name) const {
  auto it = factories_.find(name);
  return it == factories_.end() ? nullptr : it->second();
}

bool PlannerRegistry::contains(const std::string& name) const { return factories_.count(name) != 0; }

std::vector<std::string> PlannerRegistry::names() const {
  std::vector<std::string> result;
  for (const auto& [name, factory] : factories_) {
    (void)factory;
    result.push_back(name);
  }
  return result;
}

}  // namespace srf_nav
