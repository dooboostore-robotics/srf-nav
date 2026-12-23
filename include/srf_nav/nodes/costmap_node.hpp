#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <array>
#include <atomic>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/time/timer.hpp"
#include "srf_engine/topic.hpp"

#include "srf_nav/costmap/costmap.hpp"

namespace srf_nav {

// nav2_costmap_2d::Costmap2DROS 흉내.
//   플러그인 레이어(static/obstacle/inflation)를 겹쳐 costmap을 만들고 "<name>/costmap"(OccupancyGrid, latch)으로 낸다.
//   지도 마커(map_marker, srf_msgs/MapMarkers)를 쓰는 필터 (Nav2 costmap filter 대응, 마스크 이미지 대신 구역):
//     keepout_filter — kind "keepout" 구역을 막힌 칸으로 (팽창 전에)
//     speed_filter   — 로봇이 kind "speed" 구역 안이면 properties.speed_limit(m/s)을 "speed_limit"으로 낸다
//   구역이 다른 프레임이면 TF로 바꾼다. 3D 구역(box·sphere)은 바닥 투영으로 본다.
//   global_costmap은 map 기준 지도 크기, local_costmap은 odom 기준 로봇을 따라다니는 rolling window.
//   planner/controller는 이 노드의 costmap()을 읽는다 (별도 노드로 분리).
//   footprint: Nav2 와 같은 로봇 몸 다각형 "[[x, y], ...]" (robot_base_frame). 주면 robot_radius 대신 쓴다 —
//     inscribed(가장 가까운 변) 반경으로 팽창하고, costmap()->footprint 로 controller 가 자세마다 몸 충돌을 본다.
//     비거나 "[]" 면 예전처럼 robot_radius 원.
//   voxel_layer 가 있으면 <name>/costmap_voxels (PointCloud2, 비용 있는 높이 칸마다 색 점 — Viz 3D 탭) 도 낸다.
//   voxel_layer (Nav2 VoxelLayer 대응, 드론처럼 높이가 있는 로봇용): point_cloud_sources 의 PointCloud2 (map_surface · 라이다 points) 를 받아
//     min_obstacle_height ~ max_obstacle_height 의 점을 2D 칸에 찌부려 LETHAL 로 칠하고, z_voxels > 0 이면 높이 층 (costmap()->voxels) 에도 칠한다.
//     소스마다 한 메시지 = 그 소스의 지금 장애물 전부 (지난 메시지의 점은 버린다 — 지도에서 사라진 것은 costmap 에서도 사라진다).
//     2D 지도 (static_layer) 는 높이를 모르니 3D 층에는 '모르는 칸' 만 옮긴다 (벽은 점 구름으로만). keepout 은 모든 층.
//   obstacle_layer · voxel_layer 는 로봇 발자국 안을 비운다 (<층>.footprint_clearing_enabled, nav2 기본 true — 자기 팔 · 몸이 찍힌 점).
//   denoise_layer (Nav2 DenoiseLayer 대응): 센서 층 뒤, 필터 · 팽창 앞에서 외톨이 장애물 칸을 지운다. 둘 다 2D 칸만 (높이 층은 그대로).
class CostmapNode final : public srf_engine::Node {
 public:
  ~CostmapNode() override;
  explicit CostmapNode(srf_engine::Context& context, std::string name = "global_costmap",
                        std::map<std::string, srf_engine::ParamValue> parameters = {});

  [[nodiscard]] std::shared_ptr<const Costmap> costmap() const;
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> get_robot_pose() const;
  // 로봇 (robot_base_frame) 의 global_frame 높이. TF 가 없으면 nullopt
  [[nodiscard]] std::optional<double> get_robot_z() const;
  [[nodiscard]] srf_tf::Buffer& buffer() { return buffer_; }
  [[nodiscard]] std::string global_frame() const { return global_frame_.value(); }
  [[nodiscard]] std::string robot_base_frame() const { return robot_base_frame_.value(); }
  // nav2 getRobotFootprint / getInscribedRadius / getCircumscribedRadius. footprint 가 없으면 빈 목록, 두 반경 = robot_radius.
  [[nodiscard]] std::vector<srf_engine::msgs::Point> get_robot_footprint() const;
  [[nodiscard]] double get_inscribed_radius() const;
  [[nodiscard]] double get_circumscribed_radius() const;

 private:
  void on_map(const srf_engine::msgs::OccupancyGrid& map);
  void on_scan(const std::string& source, const srf_engine::msgs::LaserScan& scan);
  void on_cloud(const std::string& source, const srf_engine::msgs::PointCloud2& cloud);
  void apply_keepout(Costmap& costmap, const srf_engine::msgs::MapMarkers& markers);
  void update_speed_limit(const srf_engine::msgs::MapMarkers& markers);
  void rebuild();
  void start_timers();
  void publish_costmap();
  [[nodiscard]] bool has_layer(const std::string& layer) const;
  [[nodiscard]] double costmap_resolution() const;

  srf_engine::Parameter<std::string> global_frame_;
  srf_engine::Parameter<std::string> robot_base_frame_;
  srf_engine::Parameter<std::vector<std::string>> plugins_;
  srf_engine::Parameter<double> robot_radius_;
  srf_engine::Parameter<std::string> footprint_;
  srf_engine::Parameter<double> inflation_radius_;
  srf_engine::Parameter<double> cost_scaling_factor_;
  srf_engine::Parameter<bool> track_unknown_space_;
  srf_engine::Parameter<std::string> map_topic_;
  srf_engine::Parameter<bool> rolling_window_;
  srf_engine::Parameter<double> width_;
  srf_engine::Parameter<double> height_;
  srf_engine::Parameter<double> resolution_;
  srf_engine::Parameter<double> update_frequency_;
  srf_engine::Parameter<double> scan_period_;
  srf_engine::Parameter<std::vector<std::string>> observation_sources_;
  srf_engine::Parameter<double> obstacle_max_range_;
  srf_engine::Parameter<double> raytrace_max_range_;
  srf_engine::Parameter<std::string> markers_topic_;
  srf_engine::Parameter<std::string> speed_limit_topic_;
  std::map<std::string, srf_engine::Parameter<bool>> footprint_clearing_enabled_;  // 층 이름 → <층>.footprint_clearing_enabled (plugins 에 있는 센서 층만)
  srf_engine::Parameter<std::int64_t> minimal_group_size_, group_connectivity_type_;  // denoise_layer 가 plugins 에 있을 때만 선언한다
  // voxel_layer 가 plugins 에 있을 때만 선언한다
  srf_engine::Parameter<std::vector<std::string>> point_cloud_sources_;
  srf_engine::Parameter<double> min_obstacle_height_;
  srf_engine::Parameter<double> cloud_min_range_;  // 센서에서 이보다 가까운 구름 점은 버린다 (자기 몸 · 그리퍼)
  srf_engine::Parameter<double> max_obstacle_height_;
  srf_engine::Parameter<std::int64_t> z_voxels_;
  srf_engine::Parameter<double> z_resolution_;
  srf_engine::Parameter<double> origin_z_;

  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  mutable std::mutex mutex_;
  std::optional<srf_engine::msgs::OccupancyGrid> map_;
  std::shared_ptr<Costmap> costmap_;
  std::set<std::pair<int, int>> obstacles_;
  double last_scan_time_ = -1e18;
  std::vector<srf_engine::Subscription<srf_engine::msgs::LaserScan>> scan_subscriptions_;
  // voxel_layer: 소스별 마지막 점 구름 (global_frame). 높이 구간은 rebuild 때 거른다 (서비스로 바꾸면 바로)
  std::map<std::string, std::shared_ptr<const std::vector<std::array<float, 3>>>> clouds_;
  std::vector<srf_engine::Subscription<srf_engine::msgs::PointCloud2>> cloud_subscriptions_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> map_subscription_;
  srf_engine::Subscription<srf_engine::msgs::MapMarkers> markers_subscription_;
  std::optional<srf_engine::msgs::MapMarkers> markers_;
  double last_speed_limit_ = -1.0;
  srf_engine::Timer update_timer_;
  srf_engine::Timer speed_timer_;
};

}  // namespace srf_nav
