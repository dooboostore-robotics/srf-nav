#include "srf_nav/costmap/costmap.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <map>
#include <stdexcept>

namespace srf_nav {

namespace {
struct Kernel {
  int di = 0;
  int dj = 0;
  int value = 0;
};
}  // namespace

std::int8_t translate_cost(std::uint8_t cost) {
  if (cost == NO_INFORMATION) {
    return -1;
  }
  if (cost >= INSCRIBED_INFLATED_OBSTACLE) {
    return static_cast<std::int8_t>(cost - 154);
  }
  return cost == 0 ? 0 : static_cast<std::int8_t>(1 + (97 * (cost - 1)) / 251);
}

void line_cell(int x, int y, int x1, int y1, std::vector<std::pair<int, int>>& out) {
  const int dx = std::abs(x1 - x);
  const int dy = -std::abs(y1 - y);
  const int sx = x < x1 ? 1 : -1;
  const int sy = y < y1 ? 1 : -1;
  int error = dx + dy;
  while (x != x1 || y != y1) {
    out.emplace_back(x, y);
    const int e2 = 2 * error;
    if (e2 >= dy) {
      error += dy;
      x += sx;
    }
    if (e2 <= dx) {
      error += dx;
      y += sy;
    }
  }
}

std::optional<std::vector<srf_engine::msgs::Point>> make_footprint_from_string(const std::string& text) {
  std::vector<std::vector<double>> rows;
  std::string number;
  int depth = 0;
  const auto flush = [&]() {
    if (number.empty()) {
      return true;
    }
    if (depth != 2) {
      return false;
    }
    try {
      std::size_t used = 0;
      const double value = std::stod(number, &used);
      if (used != number.size() || !std::isfinite(value)) {
        return false;
      }
      rows.back().push_back(value);
    } catch (const std::exception&) {
      return false;
    }
    number.clear();
    return true;
  };
  for (const char c : text) {
    if (c == '[') {
      if (!number.empty() || ++depth > 2) {
        return std::nullopt;
      }
      if (depth == 2) {
        rows.emplace_back();
      }
    } else if (c == ']' || c == ',' || std::isspace(static_cast<unsigned char>(c))) {
      if (!flush() || (c == ']' && --depth < 0)) {
        return std::nullopt;
      }
    } else {
      number += c;
    }
  }
  if (depth != 0 || !number.empty() || rows.size() < 3) {
    return std::nullopt;
  }
  std::vector<srf_engine::msgs::Point> footprint;
  for (const auto& row : rows) {
    if (row.size() != 2) {
      return std::nullopt;
    }
    footprint.push_back(srf_engine::msgs::Point{row[0], row[1], 0.0});
  }
  return footprint;
}

std::pair<double, double> calculate_min_and_max_distances(const std::vector<srf_engine::msgs::Point>& footprint) {
  double min_dist = std::numeric_limits<double>::max();
  double max_dist = 0.0;
  for (std::size_t i = 0; i < footprint.size(); ++i) {
    const auto& a = footprint[i];
    const auto& b = footprint[(i + 1) % footprint.size()];
    // 원점에서 변 a-b 까지 거리
    const double ex = b.x - a.x;
    const double ey = b.y - a.y;
    const double length2 = ex * ex + ey * ey;
    const double t = length2 > 0.0 ? std::clamp(-(a.x * ex + a.y * ey) / length2, 0.0, 1.0) : 0.0;
    min_dist = std::min(min_dist, std::hypot(a.x + t * ex, a.y + t * ey));
    max_dist = std::max(max_dist, std::hypot(a.x, a.y));
  }
  return {min_dist, max_dist};
}

Costmap::Costmap(double resolution_value, int width_value, int height_value, double origin_x_value,
                 double origin_y_value)
    : resolution(resolution_value),
      width(width_value),
      height(height_value),
      origin_x(origin_x_value),
      origin_y(origin_y_value),
      costs(static_cast<std::size_t>(width_value) * static_cast<std::size_t>(height_value), FREE_SPACE) {}

std::optional<std::pair<int, int>> Costmap::world_to_map(double x, double y) const {
  if (!(resolution > 0.0)) {
    return std::nullopt;
  }
  const int i = static_cast<int>(std::floor((x - origin_x) / resolution));
  const int j = static_cast<int>(std::floor((y - origin_y) / resolution));
  if (i < 0 || j < 0 || i >= width || j >= height) {
    return std::nullopt;
  }
  return std::make_pair(i, j);
}

std::pair<double, double> Costmap::map_to_world(int i, int j) const {
  return {origin_x + (static_cast<double>(i) + 0.5) * resolution,
          origin_y + (static_cast<double>(j) + 0.5) * resolution};
}

std::uint8_t Costmap::cost_at(double x, double y) const {
  const auto cell = world_to_map(x, y);
  return cell ? cost(cell->first, cell->second) : NO_INFORMATION;
}

std::uint8_t Costmap::footprint_cost(double x, double y, double yaw) const {
  return layer_footprint_cost(costs.data(), x, y, yaw);
}

std::uint8_t Costmap::footprint_cost(double x, double y, double yaw, double z) const {
  if (!has_voxels()) {
    return footprint_cost(x, y, yaw);
  }
  const auto k = z_to_map(z);
  if (!k) {
    return LETHAL_OBSTACLE;
  }
  return layer_footprint_cost(voxels.data() + static_cast<std::size_t>(*k) * costs.size(), x, y, yaw);
}

void Costmap::enable_voxels(int layers, double layer_resolution, double bottom) {
  z_voxels = std::max(0, layers);
  z_resolution = layer_resolution;
  origin_z = bottom;
  voxels.assign(costs.size() * static_cast<std::size_t>(z_voxels), FREE_SPACE);
}

std::optional<int> Costmap::z_to_map(double z) const {
  if (!(z_resolution > 0.0) || z_voxels <= 0) {
    return std::nullopt;
  }
  const int k = static_cast<int>(std::floor((z - origin_z) / z_resolution));
  if (k < 0 || k >= z_voxels) {
    return std::nullopt;
  }
  return k;
}

std::uint8_t Costmap::cost_at(double x, double y, double z) const {
  if (!has_voxels()) {
    return cost_at(x, y);
  }
  const auto cell = world_to_map(x, y);
  const auto k = z_to_map(z);
  return cell && k ? voxel_cost(cell->first, cell->second, *k) : NO_INFORMATION;
}

void Costmap::inflate_voxels(double inscribed_radius, double inflation_radius, double cost_scaling_factor) {
  if (!has_voxels()) {
    return;
  }
  const std::size_t cells = costs.size();
  std::vector<std::uint8_t> layers(voxels.size());
  Costmap slice(resolution, width, height, origin_x, origin_y);
  for (int k = 0; k < z_voxels; ++k) {  // 층마다 2D 와 같은 팽창
    const auto begin = voxels.begin() + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(k) * cells);
    std::copy(begin, begin + static_cast<std::ptrdiff_t>(cells), slice.costs.begin());
    slice.inflate(inscribed_radius, inflation_radius, cost_scaling_factor);
    std::copy(slice.costs.begin(), slice.costs.end(), layers.begin() + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(k) * cells));
  }
  const int reach = z_resolution > 0.0 ? static_cast<int>(std::ceil(inscribed_radius / z_resolution)) : 0;
  for (int k = 0; k < z_voxels; ++k) {  // 위아래 층의 벽 · inscribed 는 몸 반경까지 INSCRIBED 로
    for (std::size_t index = 0; index < cells; ++index) {
      std::uint8_t value = layers[static_cast<std::size_t>(k) * cells + index];
      for (int dk = -reach; dk <= reach; ++dk) {
        const int other = k + dk;
        if (dk == 0 || other < 0 || other >= z_voxels) {
          continue;
        }
        const std::uint8_t near = layers[static_cast<std::size_t>(other) * cells + index];
        if (near != NO_INFORMATION && near >= INSCRIBED_INFLATED_OBSTACLE && (value == NO_INFORMATION || value < INSCRIBED_INFLATED_OBSTACLE)) {
          value = INSCRIBED_INFLATED_OBSTACLE;
        }
      }
      voxels[static_cast<std::size_t>(k) * cells + index] = value;
    }
  }
}

void Costmap::denoise(int minimal_group_size, int group_connectivity_type) {
  if (minimal_group_size <= 1) {
    return;
  }
  std::vector<bool> seen(costs.size(), false);
  std::vector<std::pair<int, int>> group;
  for (int j = 0; j < height; ++j) {
    for (int i = 0; i < width; ++i) {
      group.clear();
      const auto visit = [&](int ci, int cj) {
        if (ci < 0 || cj < 0 || ci >= width || cj >= height || cost(ci, cj) != LETHAL_OBSTACLE) return;
        const std::size_t index = static_cast<std::size_t>(cj) * static_cast<std::size_t>(width) + static_cast<std::size_t>(ci);
        if (seen[index]) return;
        seen[index] = true;
        group.emplace_back(ci, cj);
      };
      visit(i, j);
      for (std::size_t n = 0; n < group.size(); ++n) {
        const auto [ci, cj] = group[n];
        for (int dj = -1; dj <= 1; ++dj)
          for (int di = -1; di <= 1; ++di)
            if (group_connectivity_type != 4 || di == 0 || dj == 0) visit(ci + di, cj + dj);
      }
      if (static_cast<int>(group.size()) < minimal_group_size) {
        for (const auto& [ci, cj] : group) set_cost(ci, cj, FREE_SPACE);
      }
    }
  }
}

std::vector<std::pair<int, int>> Costmap::convex_polygon_cells(const std::vector<srf_engine::msgs::Point>& polygon) const {
  std::vector<std::pair<int, int>> edge, cells;
  for (std::size_t k = 0; k < polygon.size(); ++k) {
    const auto cell = [&](const srf_engine::msgs::Point& p) {
      return std::pair{static_cast<int>(std::floor((p.x - origin_x) / resolution)), static_cast<int>(std::floor((p.y - origin_y) / resolution))};
    };
    const auto [i, j] = cell(polygon[k]);
    const auto [i1, j1] = cell(polygon[(k + 1) % polygon.size()]);
    line_cell(i, j, i1, j1, edge);
    edge.emplace_back(i1, j1);
  }
  std::map<int, std::pair<int, int>> rows;  // 줄 j 마다 테두리의 가장 왼 · 오른 칸 (볼록이라 그 사이가 속이다)
  for (const auto& [i, j] : edge) {
    const auto [row, added] = rows.try_emplace(j, i, i);
    row->second = {std::min(row->second.first, i), std::max(row->second.second, i)};
  }
  for (const auto& [j, span] : rows) {
    if (j < 0 || j >= height) continue;
    for (int i = std::max(0, span.first); i <= std::min(width - 1, span.second); ++i) cells.emplace_back(i, j);
  }
  return cells;
}

std::uint8_t Costmap::layer_footprint_cost(const std::uint8_t* layer, double x, double y, double yaw) const {
  const auto at = [&](int i, int j) { return layer[static_cast<std::size_t>(j) * width + i]; };
  if (footprint.empty()) {
    const auto cell = world_to_map(x, y);
    return cell ? at(cell->first, cell->second) : NO_INFORMATION;
  }
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  std::vector<std::pair<int, int>> corners;
  for (const auto& p : footprint) {
    const auto cell = world_to_map(x + c * p.x - s * p.y, y + s * p.x + c * p.y);
    if (!cell) {
      return LETHAL_OBSTACLE;
    }
    corners.push_back(*cell);
  }
  std::vector<std::pair<int, int>> edge;
  for (std::size_t k = 0; k < corners.size(); ++k) {  // 변마다 (마지막 꼭짓점 -> 첫 꼭짓점까지 닫는다)
    const auto& [i, j] = corners[k];
    const auto& [i1, j1] = corners[(k + 1) % corners.size()];
    line_cell(i, j, i1, j1, edge);
    edge.emplace_back(i1, j1);
  }
  std::uint8_t worst = FREE_SPACE;
  for (const auto& [i, j] : edge) {
    worst = std::max(worst, at(i, j));
    if (worst >= LETHAL_OBSTACLE) {
      break;
    }
  }
  return worst;
}

Costmap Costmap::from_occupancy_grid(const srf_engine::msgs::OccupancyGrid& grid, bool track_unknown_space) {
  const int width_value = static_cast<int>(grid.info.width);
  const int height_value = static_cast<int>(grid.info.height);
  Costmap map(grid.info.resolution, width_value, height_value, grid.info.origin.position.x,
              grid.info.origin.position.y);
  if (!map.valid()) {
    return map;
  }
  const std::uint8_t unknown = track_unknown_space ? NO_INFORMATION : FREE_SPACE;
  const std::size_t cells = map.costs.size();
  for (std::size_t index = 0; index < cells && index < grid.data.size(); ++index) {
    const std::int8_t value = grid.data[index];
    map.costs[index] = value < 0 ? unknown : (value >= LETHAL_THRESHOLD ? LETHAL_OBSTACLE : FREE_SPACE);
  }
  return map;
}

void Costmap::inflate(double inscribed_radius, double inflation_radius, double cost_scaling_factor) {
  if (!valid() || !(resolution > 0.0) || !(inflation_radius > 0.0)) {
    return;
  }
  const int reach = static_cast<int>(std::ceil(inflation_radius / resolution));
  std::vector<Kernel> kernel;
  for (int di = -reach; di <= reach; ++di) {
    for (int dj = -reach; dj <= reach; ++dj) {
      const double distance = std::hypot(static_cast<double>(di), static_cast<double>(dj)) * resolution;
      if (distance <= 0.0 || distance > inflation_radius) {
        continue;
      }
      const int value = distance <= inscribed_radius
                            ? static_cast<int>(INSCRIBED_INFLATED_OBSTACLE)
                            : static_cast<int>(252.0 * std::exp(-cost_scaling_factor * (distance - inscribed_radius)));
      if (value > 0) {
        kernel.push_back(Kernel{di, dj, value});
      }
    }
  }
  std::vector<std::pair<int, int>> lethal;
  std::vector<char> lethal_map(costs.size(), 0);
  for (int j = 0; j < height; ++j) {
    for (int i = 0; i < width; ++i) {
      if (cost(i, j) == LETHAL_OBSTACLE) {
        lethal.emplace_back(i, j);
        lethal_map[static_cast<std::size_t>(j) * width + i] = 1;
      }
    }
  }
  for (const auto& [i, j] : lethal) {
    bool edge = false;
    for (const auto& [di, dj] : {std::pair{1, 0}, std::pair{-1, 0}, std::pair{0, 1}, std::pair{0, -1}}) {
      const int ni = i + di;
      const int nj = j + dj;
      if (ni < 0 || nj < 0 || ni >= width || nj >= height ||
          lethal_map[static_cast<std::size_t>(nj) * width + ni] == 0) {
        edge = true;
        break;
      }
    }
    if (!edge) {
      continue;
    }
    for (const auto& item : kernel) {
      const int x = i + item.di;
      const int y = j + item.dj;
      if (x < 0 || y < 0 || x >= width || y >= height) {
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(y) * width + x;
      const std::uint8_t old = costs[index];
      const auto value = static_cast<std::uint8_t>(item.value);
      if (old == NO_INFORMATION) {
        if (value >= INSCRIBED_INFLATED_OBSTACLE) {
          costs[index] = value;
        }
      } else if (old < value) {
        costs[index] = value;
      }
    }
  }
}

srf_engine::msgs::OccupancyGrid Costmap::to_message(const srf_engine::msgs::Header& header) const {
  srf_engine::msgs::OccupancyGrid message;
  message.header = header;
  message.info.map_load_time = header.stamp;
  message.info.resolution = resolution;
  message.info.width = static_cast<std::uint32_t>(std::max(0, width));
  message.info.height = static_cast<std::uint32_t>(std::max(0, height));
  message.info.origin.position = {origin_x, origin_y, 0.0};
  message.info.origin.orientation = {};
  message.data.resize(costs.size());
  for (std::size_t index = 0; index < costs.size(); ++index) {
    message.data[index] = translate_cost(costs[index]);
  }
  return message;
}

}  // namespace srf_nav
