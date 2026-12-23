#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_nav {

// nav2_costmap_2d의 Costmap2D 흉내: 칸마다 0~255 비용.
inline constexpr std::uint8_t FREE_SPACE = 0;
inline constexpr std::uint8_t INSCRIBED_INFLATED_OBSTACLE = 253;
inline constexpr std::uint8_t LETHAL_OBSTACLE = 254;
inline constexpr std::uint8_t NO_INFORMATION = 255;
inline constexpr int LETHAL_THRESHOLD = 65;  // OccupancyGrid 65% 이상 = 벽

// 비용 -> OccupancyGrid 값 (nav2의 cost_translation_table과 같은 규칙).
std::int8_t translate_cost(std::uint8_t cost);

// (x, y)부터 (x1, y1) 앞까지 지나는 칸 (Bresenham, 끝 칸은 빼고).
void line_cell(int x, int y, int x1, int y1, std::vector<std::pair<int, int>>& out);

// nav2_costmap_2d::makeFootprintFromString 흉내: "[[x, y], [x, y], ...]" (점 3개 이상). 형식이 틀리면 nullopt.
std::optional<std::vector<srf_engine::msgs::Point>> make_footprint_from_string(const std::string& text);
// nav2_costmap_2d::calculateMinAndMaxDistances 흉내: 원점에서 다각형까지 (가장 가까운 변 = inscribed, 가장 먼 꼭짓점 = circumscribed).
std::pair<double, double> calculate_min_and_max_distances(const std::vector<srf_engine::msgs::Point>& footprint);

class Costmap {
 public:
  Costmap() = default;
  Costmap(double resolution, int width, int height, double origin_x = 0.0, double origin_y = 0.0);

  [[nodiscard]] bool valid() const { return width > 0 && height > 0 && costs.size() == static_cast<std::size_t>(width) * height; }
  [[nodiscard]] std::optional<std::pair<int, int>> world_to_map(double x, double y) const;
  [[nodiscard]] std::pair<double, double> map_to_world(int i, int j) const;
  [[nodiscard]] std::uint8_t cost(int i, int j) const { return costs[static_cast<std::size_t>(j) * width + i]; }
  [[nodiscard]] std::uint8_t cost_at(double x, double y) const;
  // nav2 FootprintCollisionChecker::footprintCostAtPose 흉내: (x, y, yaw) 자세의 footprint 테두리 칸 중 가장 높은 비용.
  //   꼭짓점이 지도 밖이면 LETHAL. footprint 가 비면 (robot_radius 원) 중심 칸 비용.
  [[nodiscard]] std::uint8_t footprint_cost(double x, double y, double yaw) const;
  void set_cost(int i, int j, std::uint8_t value) { costs[static_cast<std::size_t>(j) * width + i] = value; }

  // 3D (드론처럼 높이가 있는 로봇): z_voxels > 0 이면 칸마다 높이 층 비용 (voxels) 을 더 둔다.
  //   층 k = [origin_z + k * z_resolution, + z_resolution). costs 는 그대로 2D (높이 구간을 바닥에 찌부린 것 — 2D 플래너 · 화면용).
  //   voxels 가 비면 (z_voxels 0) 예전 2D costmap 그대로 — 아래 z 를 받는 함수들도 2D 로 답한다.
  [[nodiscard]] bool has_voxels() const {
    return z_voxels > 0 && voxels.size() == costs.size() * static_cast<std::size_t>(z_voxels);
  }
  void enable_voxels(int layers, double layer_resolution, double bottom);  // 모든 층을 FREE 로 만든다
  [[nodiscard]] std::optional<int> z_to_map(double z) const;
  [[nodiscard]] double map_to_z(int k) const { return origin_z + (static_cast<double>(k) + 0.5) * z_resolution; }
  [[nodiscard]] std::uint8_t voxel_cost(int i, int j, int k) const { return voxels[voxel_index(i, j, k)]; }
  void set_voxel_cost(int i, int j, int k, std::uint8_t value) { voxels[voxel_index(i, j, k)] = value; }
  // (x, y, z) 의 비용: 3D 면 그 높이 층 (층 밖은 NO_INFORMATION), 2D 면 cost_at(x, y).
  [[nodiscard]] std::uint8_t cost_at(double x, double y, double z) const;
  // footprint_cost 의 3D 판: 그 높이 층에서 몸 다각형을 본다 (층 밖은 LETHAL). 2D 면 footprint_cost(x, y, yaw).
  [[nodiscard]] std::uint8_t footprint_cost(double x, double y, double yaw, double z) const;
  // 층마다 2D 팽창 (inflate) 을 하고, 위아래로는 inscribed 반경까지 INSCRIBED 를 번지게 한다.
  //   shortcut: 위아래는 원기둥 근사 (기울기 비용 없이 inscribed 까지만) — 정밀한 3D 거리 변환이 필요해지면 바꾼다.
  void inflate_voxels(double inscribed_radius, double inflation_radius, double cost_scaling_factor);

  [[nodiscard]] static Costmap from_occupancy_grid(const srf_engine::msgs::OccupancyGrid& grid, bool track_unknown_space = true);
  void inflate(double inscribed_radius, double inflation_radius, double cost_scaling_factor);
  // nav2_costmap_2d::DenoiseLayer 흉내: 이어진 칸이 minimal_group_size 보다 적은 LETHAL 무리를 FREE 로 (connectivity 4 | 8). costs 만 — voxels 는 그대로.
  void denoise(int minimal_group_size, int group_connectivity_type);
  // nav2 setConvexPolygonCost 가 칠하는 칸: 볼록 다각형 (costmap 프레임) 의 테두리와 속. 지도 밖은 뺀다.
  [[nodiscard]] std::vector<std::pair<int, int>> convex_polygon_cells(const std::vector<srf_engine::msgs::Point>& polygon) const;
  [[nodiscard]] srf_engine::msgs::OccupancyGrid to_message(const srf_engine::msgs::Header& header) const;

  double resolution = 0.05;
  int width = 0;
  int height = 0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<std::uint8_t> costs;
  std::vector<srf_engine::msgs::Point> footprint;  // 로봇 몸 다각형 (robot_base_frame). 비면 robot_radius 원 — CostmapNode 가 채운다
  int z_voxels = 0;            // 높이 층 수. 0 = 2D
  double z_resolution = 0.2;   // 층 두께 (m)
  double origin_z = 0.0;       // 맨 아래 층의 바닥 높이 (m)
  std::vector<std::uint8_t> voxels;  // [k][j][i] — 층 하나가 costs 와 같은 꼴

 private:
  [[nodiscard]] std::size_t voxel_index(int i, int j, int k) const {
    return (static_cast<std::size_t>(k) * static_cast<std::size_t>(height) + static_cast<std::size_t>(j)) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(i);
  }
  [[nodiscard]] std::uint8_t layer_footprint_cost(const std::uint8_t* layer, double x, double y, double yaw) const;
};

}  // namespace srf_nav
