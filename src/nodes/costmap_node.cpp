#include "srf_nav/nodes/costmap_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_engine/qos.hpp"

namespace srf_nav {

namespace {
// 높이 층 costmap 을 화면용 점 구름으로 (Viz 3D 탭): 칸 가운데에 점, 색은 2D costmap 팔레트 (낮음 파랑 → 높음 빨강 · 몸 안 청록 · 벽 자홍).
//   장애물 (lethal) 은 겉 칸만 보낸다 (여섯 이웃 중 장애물이 아닌 칸이 있다 — 속은 안 보인다): 화면이 껍질로 그린다.
//   rgb 의 맨 위 바이트 (점마다 16 번째 바이트) = 비용 (1 ~ 253), 장애물은 254, 위가 뚫린 장애물 (지붕 · 꼭대기) 은 255 — 화면이 불투명한 껍질 · 옅어지는 둘레로 나눠 그린다
// shortcut: 점이 kMaxVoxelPoints 를 넘으면 팽창 꼬리를 빼고 (몸 안 · 벽만), 그래도 넘으면 건너뛰며 보낸다 (메시지 한 장 4 MiB 한계) — 큰 지도에서 성기면 둘레만 잘라 보낸다
srf_engine::msgs::PointCloud2 voxel_cloud(const Costmap& costmap, const std::string& frame, double stamp) {
  constexpr std::size_t kMaxVoxelPoints = 120000;
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  std::vector<std::uint8_t> kinds;
  const auto lethal = [&costmap](int i, int j, int k) {  // 지도 밖 · 바닥 아래는 장애물로 친다 (지도 가장자리 · 밑면을 껍질로 안 보낸다), 맨 위 층의 위는 뚫린 것으로
    if (k >= costmap.z_voxels) return false;
    if (i < 0 || j < 0 || k < 0 || i >= costmap.width || j >= costmap.height) return true;
    return costmap.voxel_cost(i, j, k) == LETHAL_OBSTACLE;
  };
  for (const std::uint8_t least : {std::uint8_t{1}, INSCRIBED_INFLATED_OBSTACLE}) {
    points.clear(), colors.clear(), kinds.clear();
    for (int k = 0; k < costmap.z_voxels; ++k)
      for (int j = 0; j < costmap.height; ++j)
        for (int i = 0; i < costmap.width; ++i) {
          const std::uint8_t cost = costmap.voxel_cost(i, j, k);
          if (cost < least || cost == NO_INFORMATION) continue;
          const bool open_top = !lethal(i, j, k + 1);
          if (cost == LETHAL_OBSTACLE && !open_top && lethal(i - 1, j, k) && lethal(i + 1, j, k) && lethal(i, j - 1, k) && lethal(i, j + 1, k) && lethal(i, j, k - 1)) continue;  // 속
          kinds.push_back(cost == LETHAL_OBSTACLE ? (open_top ? 255 : 254) : std::min<std::uint8_t>(cost, 253));
          const auto [x, y] = costmap.map_to_world(i, j);
          points.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(costmap.map_to_z(k))});
          const auto t = static_cast<std::uint8_t>(255 * std::min<int>(cost, 252) / 252);
          colors.push_back(cost >= LETHAL_OBSTACLE ? std::array<std::uint8_t, 3>{255, 0, 255}
                           : cost >= INSCRIBED_INFLATED_OBSTACLE ? std::array<std::uint8_t, 3>{0, 255, 255} : std::array<std::uint8_t, 3>{t, 0, static_cast<std::uint8_t>(255 - t)});
        }
    if (points.size() <= kMaxVoxelPoints) break;
  }
  if (const std::size_t step = points.size() / kMaxVoxelPoints + 1; step > 1) {
    std::size_t kept = 0;
    for (std::size_t index = 0; index < points.size(); index += step, ++kept) points[kept] = points[index], colors[kept] = colors[index], kinds[kept] = kinds[index];
    points.resize(kept), colors.resize(kept), kinds.resize(kept);
  }
  auto cloud = srf_engine::make_cloud(points, colors, frame, stamp);
  if (cloud.point_step >= 16)
    for (std::size_t index = 0; index < kinds.size(); ++index) cloud.data[index * cloud.point_step + 15] = kinds[index];
  return cloud;
}

bool valid_layer(const std::string& name) {
  return name == "static_layer" || name == "obstacle_layer" || name == "voxel_layer" || name == "denoise_layer" ||
         name == "inflation_layer" || name == "keepout_filter" || name == "speed_filter";
}

}  // namespace

CostmapNode::CostmapNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      global_frame_(declare_parameter<std::string>("global_frame", "map")),
      robot_base_frame_(declare_parameter<std::string>("robot_base_frame", "base_footprint")),
      plugins_(declare_parameter<std::vector<std::string>>(
          "plugins", {"static_layer", "inflation_layer"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
          [](const std::vector<std::string>& values) {
            return std::all_of(values.begin(), values.end(), valid_layer);
          })),
      // 모양·팽창 값은 서비스로 바꾸면 바로 다시 칠한다 (정적 지도만이면 새 지도가 올 때까지 안 바뀌므로)
      robot_radius_(declare_parameter<double>("robot_radius", 0.1, [](double value) { return value > 0.0; },
                                              [this](const double&) { rebuild(); })),
      footprint_(declare_parameter<std::string>("footprint", "[]",
                                                [](const std::string& value) {
                                                  return value.empty() || value == "[]" ||
                                                         make_footprint_from_string(value).has_value();
                                                },
                                                [this](const std::string&) { rebuild(); })),
      inflation_radius_(declare_parameter<double>("inflation_radius", 0.55,
                                                  [](double value) { return value > 0.0; },
                                                  [this](const double&) { rebuild(); })),
      cost_scaling_factor_(declare_parameter<double>("cost_scaling_factor", 3.0,
                                                     [](double value) { return value > 0.0; },
                                                     [this](const double&) { rebuild(); })),
      track_unknown_space_(declare_parameter<bool>("track_unknown_space", true, nullptr, [this](const bool&) { rebuild(); })),
      map_topic_(declare_parameter<std::string>("map_topic", "map", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      rolling_window_(declare_parameter<bool>("rolling_window", false, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      width_(declare_parameter<double>("width", 3.0, [](double value) { return value > 0.0; },
                                       [this](const double&) { rebuild(); })),
      height_(declare_parameter<double>("height", 3.0, [](double value) { return value > 0.0; },
                                        [this](const double&) { rebuild(); })),
      resolution_(declare_parameter<double>("resolution", 0.05, [](double value) { return value > 0.0; },
                                            [this](const double&) {
                                              {
                                                std::lock_guard<std::mutex> lock(mutex_);
                                                obstacles_.clear();  // 옛 해상도 칸 번호라 버린다 (다음 스캔이 다시 찍는다)
                                              }
                                              rebuild();
                                            })),
      update_frequency_(declare_parameter<double>("update_frequency", 5.0,
                                                  [](double value) { return value > 0.0; },
                                                  [this](const double&) { start_timers(); })),
      scan_period_(declare_parameter<double>("scan_period", 0.0, [](double value) { return value >= 0.0; })),
      observation_sources_(declare_parameter<std::vector<std::string>>("observation_sources", {"scan"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      obstacle_max_range_(declare_parameter<double>("obstacle_max_range", 2.5,
                                                    [](double value) { return value > 0.0; })),
      raytrace_max_range_(declare_parameter<double>("raytrace_max_range", 3.0,
                                                   [](double value) { return value > 0.0; })),
      markers_topic_(declare_parameter<std::string>("markers_topic", "map_markers", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      speed_limit_topic_(declare_parameter<std::string>("speed_limit_topic", "speed_limit")) {
  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  // 구독 (latch 된 지도가 바로 rebuild 를 부른다) 보다 먼저
  for (const std::string layer : {"obstacle_layer", "voxel_layer"})
    if (has_layer(layer))
      footprint_clearing_enabled_[layer] = declare_parameter<bool>(layer + ".footprint_clearing_enabled", true, nullptr, [this](const bool&) { rebuild(); });
  if (has_layer("denoise_layer")) {
    const auto redenoise = [this](const std::int64_t&) { rebuild(); };
    minimal_group_size_ = declare_parameter<std::int64_t>("denoise_layer.minimal_group_size", 2, [](std::int64_t value) { return value >= 1 && value <= 1'000'000; }, redenoise);
    group_connectivity_type_ = declare_parameter<std::int64_t>("denoise_layer.group_connectivity_type", 8, [](std::int64_t value) { return value == 4 || value == 8; }, redenoise);
  }
  // voxel_layer 파라미터는 구독 (latch 된 지도가 바로 rebuild 를 부른다) 보다 먼저
  if (has_layer("voxel_layer")) {
    const auto relayer = [this](const auto&) { rebuild(); };
    point_cloud_sources_ = declare_parameter<std::vector<std::string>>("point_cloud_sources", {"map_surface"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
    min_obstacle_height_ = declare_parameter<double>("min_obstacle_height", 0.05, nullptr, relayer);  // 바닥 점은 장애물이 아니다
    cloud_min_range_ = declare_parameter<double>("cloud_min_range", 0.0, [](double value) { return value >= 0.0; });
    max_obstacle_height_ = declare_parameter<double>("max_obstacle_height", 2.0, nullptr, relayer);
    z_voxels_ = declare_parameter<std::int64_t>("z_voxels", 16, [](std::int64_t value) { return value >= 0 && value <= 1024; }, relayer);
    z_resolution_ = declare_parameter<double>("z_resolution", 0.2, [](double value) { return value > 0.0; }, relayer);
    origin_z_ = declare_parameter<double>("origin_z", 0.0, nullptr, relayer);
    for (const auto& source : point_cloud_sources_.value()) {
      const auto topic = declare_parameter<std::string>(source + ".topic", source, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
      cloud_subscriptions_.push_back(subscribe<srf_engine::msgs::PointCloud2>(
          topic, [this, source](const srf_engine::msgs::PointCloud2& cloud) { on_cloud(source, cloud); }, srf_engine::QOS_SENSOR_DATA));
    }
  }
  // 계획·회피는 이 costmap 을 계속 쓰므로 계산은 두고 발행만 켜고 끈다. 끄면 빈 것을 한 번 내서 화면의 마지막 격자를 지우고, 켜면 바로 현재 것을 낸다.
  const auto redraw = [this](bool on) { if (on) publish_costmap(); };
  switch_topic(this->name() + "/costmap", {.clear = true, .on_change = redraw});
  if (has_layer("voxel_layer")) switch_topic(this->name() + "/costmap_voxels", {.clear = true, .on_change = redraw});
  if (has_layer("speed_filter")) switch_topic(speed_limit_topic_.value(), {.parameter = "enable_speed_limit", .warning = "the speed limit does not change at the edge of a slow zone"});
  if (has_layer("static_layer")) {
    map_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>(
        map_topic_.value(), [this](const srf_engine::msgs::OccupancyGrid& map) { on_map(map); }, srf_engine::QOS_LATCHED);
  }
  if (has_layer("keepout_filter") || has_layer("speed_filter")) {
    markers_subscription_ = subscribe<srf_engine::msgs::MapMarkers>(
        markers_topic_.value(),
        [this](const srf_engine::msgs::MapMarkers& markers) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            markers_ = markers;
          }
          if (has_layer("keepout_filter")) {
            rebuild();  // 구역이 바뀌면 바로 칠한다
          }
        },
        srf_engine::QOS_LATCHED);
  }
  if (has_layer("obstacle_layer")) {
    for (const auto& source : observation_sources_.value()) {
      const auto topic = declare_parameter<std::string>(source + ".topic", source, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
      scan_subscriptions_.push_back(subscribe<srf_engine::msgs::LaserScan>(
          topic, [this, source](const srf_engine::msgs::LaserScan& scan) { on_scan(source, scan); }, srf_engine::QOS_SENSOR_DATA));
    }
  }
  // nav2 ClearEntireCostmap: 센서가 찍은 것만 잊는다 (지도 · 구역은 그대로). 자리를 고친 뒤처럼 옛 자국이 남았을 때 부른다. 다음 스캔이 다시 찍는다
  create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(this->name() + "/clear_entirely_" + this->name(), [this](const srf_engine::msgs::TriggerRequest&) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      obstacles_.clear(), clouds_.clear();
    }
    rebuild();
    return srf_engine::msgs::TriggerResponse{true, ""};
  });
  start_timers();
  logger().info("costmap '%s': frame=%s plugins=%zu rolling=%s", this->name().c_str(),
                global_frame_.value().c_str(), plugins_.value().size(),
                rolling_window_.value() ? "true" : "false");
}

CostmapNode::~CostmapNode() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

// update_frequency 를 서비스로 바꾸면 새 주기로 다시 만든다. 어떤 타이머가 있는지는 plugins · rolling_window (읽기 전용) 로 정해진다
void CostmapNode::start_timers() {
  const double period = 1.0 / update_frequency_.value();
  if (rolling_window_.value() || has_layer("obstacle_layer") || has_layer("voxel_layer")) {
    update_timer_.cancel();
    update_timer_ = create_timer(period, [this] { rebuild(); });
  }
  if (has_layer("speed_filter")) {  // 로봇이 움직이면 들어간 구역이 바뀐다 → 주기적으로
    speed_timer_.cancel();
    speed_timer_ = create_timer(period, [this] {
      std::optional<srf_engine::msgs::MapMarkers> markers;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        markers = markers_;
      }
      if (markers) {
        update_speed_limit(*markers);
      }
    });
  }
}

bool CostmapNode::has_layer(const std::string& layer) const {
  const auto values = plugins_.value();
  return std::find(values.begin(), values.end(), layer) != values.end();
}

std::shared_ptr<const Costmap> CostmapNode::costmap() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return costmap_;
}

std::vector<srf_engine::msgs::Point> CostmapNode::get_robot_footprint() const {
  const std::string value = footprint_.value();
  if (value.empty() || value == "[]") {
    return {};
  }
  return make_footprint_from_string(value).value_or(std::vector<srf_engine::msgs::Point>{});
}

double CostmapNode::get_inscribed_radius() const {
  const auto footprint = get_robot_footprint();
  return footprint.empty() ? robot_radius_.value() : calculate_min_and_max_distances(footprint).first;
}

double CostmapNode::get_circumscribed_radius() const {
  const auto footprint = get_robot_footprint();
  return footprint.empty() ? robot_radius_.value() : calculate_min_and_max_distances(footprint).second;
}

double CostmapNode::costmap_resolution() const {
  if (rolling_window_.value()) {
    return resolution_.value();
  }
  return map_ ? map_->info.resolution : resolution_.value();
}

std::optional<srf_engine::msgs::Pose2D> CostmapNode::get_robot_pose() const {
  try {
    const srf_engine::msgs::TransformStamped transform =
        buffer_.lookup_transform(global_frame_.value(), robot_base_frame_.value());
    return srf_engine::msgs::Pose2D{transform.transform.translation.x, transform.transform.translation.y,
                        srf_engine::math::yaw_of(transform.transform.rotation)};
  } catch (const srf_tf::TransformException&) {
    return std::nullopt;
  }
}

std::optional<double> CostmapNode::get_robot_z() const {
  try {
    return buffer_.lookup_transform(global_frame_.value(), robot_base_frame_.value()).transform.translation.z;
  } catch (const srf_tf::TransformException&) {
    return std::nullopt;
  }
}

void CostmapNode::on_cloud(const std::string& source, const srf_engine::msgs::PointCloud2& cloud) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!srf_engine::read_cloud(cloud, points, colors)) {
    return;
  }
  if (const double near = cloud_min_range_.value(); near > 0.0) {  // 센서 좌표 그대로일 때: 카메라 바로 앞 (그리퍼 · D435 최소 거리 안) 은 장애물이 아니다
    std::erase_if(points, [near](const auto& p) { return p[0] * p[0] + p[1] * p[1] + p[2] * p[2] < near * near; });
  }
  if (!cloud.header.frame_id.empty() && cloud.header.frame_id != global_frame_.value()) {
    // 구름을 찍은 때의 자세로 옮긴다 (on_scan 과 같다). 최신 자세로 옮기면 카메라 지연 (수십 ms) 동안 돈 만큼 장애물이 밀려 찍힌다
    srf_engine::msgs::Transform transform;
    try {
      transform = buffer_.lookup_transform(global_frame_.value(), cloud.header.frame_id,
                                           cloud.header.stamp == 0.0 ? std::nullopt : std::optional<double>(cloud.header.stamp)).transform;
    } catch (const srf_tf::TransformException&) {
      try {
        transform = buffer_.lookup_transform(global_frame_.value(), cloud.header.frame_id).transform;
      } catch (const srf_tf::TransformException&) {
        return;  // 아직 TF 가 없다
      }
    }
    for (auto& p : points) {
      const auto q = srf_engine::math::apply(transform, srf_engine::msgs::Point{p[0], p[1], p[2]});
      p = {static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  clouds_[source] = std::make_shared<const std::vector<std::array<float, 3>>>(std::move(points));
}

void CostmapNode::on_map(const srf_engine::msgs::OccupancyGrid& map) {
  const bool empty = map.info.width == 0 || map.info.height == 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (empty) {
      map_.reset();
      if (!rolling_window_.value()) {
        costmap_.reset();
      }
    } else {
      map_ = map;
    }
  }
  if (empty && !rolling_window_.value()) {
    publish_costmap();
    return;
  }
  rebuild();
}

void CostmapNode::on_scan(const std::string& source, const srf_engine::msgs::LaserScan& scan) {
  (void)source;
  if (scan_period_.value() > 0.0) {
    const double current = now();
    if (current - last_scan_time_ < scan_period_.value()) {
      return;
    }
    last_scan_time_ = current;
  }
  const double resolution = costmap_resolution();
  if (!(resolution > 0.0)) {
    return;
  }
  srf_engine::msgs::TransformStamped transform;
  try {
    transform = buffer_.lookup_transform(global_frame_.value(), scan.header.frame_id,
                                         scan.header.stamp == 0.0 ? std::nullopt
                                                                  : std::optional<double>(scan.header.stamp));
  } catch (const srf_tf::TransformException&) {
    try {
      transform = buffer_.lookup_transform(global_frame_.value(), scan.header.frame_id);
    } catch (const srf_tf::TransformException&) {
      return;
    }
  }
  const double yaw = srf_engine::math::yaw_of(transform.transform.rotation);
  const double ox = transform.transform.translation.x;
  const double oy = transform.transform.translation.y;
  const int origin_i = static_cast<int>(std::floor(ox / resolution));
  const int origin_j = static_cast<int>(std::floor(oy / resolution));
  std::set<std::pair<int, int>> marks;
  std::set<std::pair<int, int>> clears;
  for (std::size_t index = 0; index < scan.ranges.size(); ++index) {
    const float range = scan.ranges[index];
    if (std::isnan(range)) continue;  // 재지 못한 광선 (제 몸에 가림 — REP 117): 뒤에 무엇이 있는지 모르니 알던 장애물을 지우지 않는다. inf 는 "끝까지 아무것도 없다"
    const bool hit = std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
    const double reach = std::min(hit ? static_cast<double>(range) : scan.range_max, raytrace_max_range_.value());
    const double angle = yaw + scan.angle_min + static_cast<double>(index) * scan.angle_increment;
    const int end_i = static_cast<int>(std::floor((ox + reach * std::cos(angle)) / resolution));
    const int end_j = static_cast<int>(std::floor((oy + reach * std::sin(angle)) / resolution));
    std::vector<std::pair<int, int>> line;
    line_cell(origin_i, origin_j, end_i, end_j, line);
    clears.insert(line.begin(), line.end());
    if (hit && range <= obstacle_max_range_.value()) {
      marks.emplace(static_cast<int>(std::floor((ox + range * std::cos(angle)) / resolution)),
                    static_cast<int>(std::floor((oy + range * std::sin(angle)) / resolution)));
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& cell : clears) {
    if (marks.count(cell) == 0) {
      obstacles_.erase(cell);
    }
  }
  obstacles_.insert(marks.begin(), marks.end());
  if (rolling_window_.value()) {  // 창을 벗어난 칸은 다시 지워질 일이 없다: 두면 달리는 내내 쌓이고 rebuild 마다 통째로 복사된다
    const int reach_i = static_cast<int>(width_.value() / resolution) + 2, reach_j = static_cast<int>(height_.value() / resolution) + 2;
    std::erase_if(obstacles_, [&](const std::pair<int, int>& cell) {
      return std::abs(cell.first - origin_i) > reach_i || std::abs(cell.second - origin_j) > reach_j;
    });
  }
}

void CostmapNode::rebuild() {
  srf_engine::msgs::OccupancyGrid map_copy;
  bool has_map = false;
  std::set<std::pair<int, int>> obstacles;
  std::map<std::string, std::shared_ptr<const std::vector<std::array<float, 3>>>> clouds;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_) {
      map_copy = *map_;
      has_map = true;
    }
    obstacles = obstacles_;
    clouds = clouds_;
  }
  std::shared_ptr<Costmap> costmap;
  if (rolling_window_.value()) {
    const auto pose = get_robot_pose();
    if (!pose) {
      return;
    }
    const double resolution = resolution_.value();
    const int width = std::max(1, static_cast<int>(std::lround(width_.value() / resolution)));
    const int height = std::max(1, static_cast<int>(std::lround(height_.value() / resolution)));
    const double origin_x =
        std::floor((pose->x - width_.value() / 2.0) / resolution) * resolution;
    const double origin_y =
        std::floor((pose->y - height_.value() / 2.0) / resolution) * resolution;
    costmap = std::make_shared<Costmap>(resolution, width, height, origin_x, origin_y);
    if (has_layer("static_layer") && has_map && map_copy.header.frame_id == global_frame_.value()) {
      const Costmap static_map = Costmap::from_occupancy_grid(map_copy, track_unknown_space_.value());
      for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
          const auto world = costmap->map_to_world(i, j);
          const auto cell = static_map.world_to_map(world.first, world.second);
          costmap->set_cost(i, j, cell ? static_map.cost(cell->first, cell->second) : FREE_SPACE);
        }
      }
    }
  } else if (has_layer("static_layer") && has_map) {
    costmap = std::make_shared<Costmap>(Costmap::from_occupancy_grid(map_copy, track_unknown_space_.value()));
  } else {
    return;
  }
  if (!costmap || !costmap->valid()) {
    return;
  }
  // nav2 obstacle_layer · voxel_layer 의 footprint_clearing_enabled: 로봇이 선 자리는 비었다 (팔 · 몸이 찍힌 점). 그 센서 층만 — 지도의 벽은 그대로
  std::set<std::pair<int, int>> body;
  if (has_layer("obstacle_layer") || has_layer("voxel_layer")) {
    if (const auto pose = get_robot_pose()) {
      auto footprint = get_robot_footprint();
      if (footprint.empty()) {  // nav2 makeFootprintFromRadius: 16 각형
        for (int k = 0; k < 16; ++k) footprint.push_back({robot_radius_.value() * std::cos(k * M_PI / 8.0), robot_radius_.value() * std::sin(k * M_PI / 8.0), 0.0});
      }
      for (auto& p : footprint)
        p = srf_engine::msgs::Point{pose->x + std::cos(pose->theta) * p.x - std::sin(pose->theta) * p.y, pose->y + std::sin(pose->theta) * p.x + std::cos(pose->theta) * p.y, 0.0};
      const auto cells = costmap->convex_polygon_cells(footprint);
      body.insert(cells.begin(), cells.end());
    }
  }
  const auto cleared = [&](const std::string& layer, const std::pair<int, int>& cell) {
    return body.count(cell) > 0 && footprint_clearing_enabled_.at(layer).value();
  };
  if (has_layer("obstacle_layer")) {
    // obstacles_는 global_frame의 (0,0) 기준 resolution 격자다. 지도 origin이 격자에 맞지 않아도
    // 되도록 칸 중심을 world로 바꾼 뒤 이 costmap의 칸으로 다시 찾는다.
    const double stored_resolution = costmap_resolution();
    for (const auto& [ci, cj] : obstacles) {
      const double x = (static_cast<double>(ci) + 0.5) * stored_resolution;
      const double y = (static_cast<double>(cj) + 0.5) * stored_resolution;
      const auto cell = costmap->world_to_map(x, y);
      if (cell && cleared("obstacle_layer", *cell)) {  // 기억에서도 지운다 (nav2 는 층의 격자에 FREE 를 쓴다)
        std::lock_guard<std::mutex> lock(mutex_);
        obstacles_.erase({ci, cj});
      } else if (cell) {
        costmap->set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
      }
    }
  }
  if (has_layer("voxel_layer")) {
    if (z_voxels_.value() > 0) {
      costmap->enable_voxels(static_cast<int>(z_voxels_.value()), z_resolution_.value(), origin_z_.value());
      const std::size_t cells = costmap->costs.size();
      for (std::size_t index = 0; index < cells; ++index) {  // 2D 지도는 높이를 모른다: 모르는 칸만 모든 층에
        if (costmap->costs[index] == NO_INFORMATION) {
          for (int k = 0; k < costmap->z_voxels; ++k) {
            costmap->voxels[static_cast<std::size_t>(k) * cells + index] = NO_INFORMATION;
          }
        }
      }
    }
    const double low = min_obstacle_height_.value();
    const double high = max_obstacle_height_.value();
    for (const auto& [source, points] : clouds) {
      (void)source;
      for (const auto& p : *points) {
        if (!(p[2] >= low) || !std::isfinite(p[0]) || !std::isfinite(p[1])) {  // NaN 은 어느 비교에도 걸리지 않는다
          continue;
        }
        const auto cell = costmap->world_to_map(p[0], p[1]);
        if (!cell) {
          continue;
        }
        // max_obstacle_height 는 2D 만: 바퀴 로봇은 책상 밑으로 지나가지만 높이 층은 천장까지 안다
        if (p[2] <= high && !cleared("voxel_layer", *cell)) costmap->set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
        if (const auto k = costmap->z_to_map(p[2]); k && costmap->has_voxels()) {
          costmap->set_voxel_cost(cell->first, cell->second, *k, LETHAL_OBSTACLE);
        }
      }
    }
  }
  if (has_layer("denoise_layer")) {
    costmap->denoise(static_cast<int>(minimal_group_size_.value()), static_cast<int>(group_connectivity_type_.value()));
  }
  std::optional<srf_engine::msgs::MapMarkers> markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  if (markers && has_layer("keepout_filter")) {
    apply_keepout(*costmap, *markers);
  }
  costmap->footprint = get_robot_footprint();
  if (has_layer("inflation_layer")) {
    // Nav2 와 같이 inscribed 반경 안은 INSCRIBED, 그 밖은 지수로 줄어든다 (footprint 가 없으면 robot_radius)
    costmap->inflate(get_inscribed_radius(), inflation_radius_.value(), cost_scaling_factor_.value());
    costmap->inflate_voxels(get_inscribed_radius(), inflation_radius_.value(), cost_scaling_factor_.value());
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    costmap_ = std::move(costmap);
  }
  publish_costmap();
}

namespace {

// 구역 바닥 다각형을 global 프레임으로 (같은 프레임이면 그대로, 아니면 TF).
std::optional<std::vector<srf_engine::msgs::Point>> footprint_in(const srf_tf::Buffer& buffer, const srf_engine::msgs::MapZone& zone,
                                                     const std::string& frame) {
  auto points = srf_map::zone_footprint(zone);
  if (zone.frame_id.empty() || zone.frame_id == frame) {
    return points;
  }
  try {
    const auto t = buffer.lookup_transform(frame, zone.frame_id).transform;
    for (auto& p : points) {
      p = srf_engine::math::apply(t, p);
    }
    return points;
  } catch (const std::exception&) {
    return std::nullopt;  // 아직 TF가 없다
  }
}

bool inside(const std::vector<srf_engine::msgs::Point>& p, double x, double y) {
  bool in = false;
  for (std::size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) {
    if (((p[i].y > y) != (p[j].y > y)) && (x < (p[j].x - p[i].x) * (y - p[i].y) / (p[j].y - p[i].y) + p[i].x)) {
      in = !in;
    }
  }
  return in;
}

}  // namespace

void CostmapNode::apply_keepout(Costmap& costmap, const srf_engine::msgs::MapMarkers& markers) {
  for (const auto& zone : markers.zones) {
    if (zone.kind != "keepout") {
      continue;
    }
    const auto polygon = footprint_in(buffer_, zone, global_frame_.value());
    if (!polygon || polygon->size() < 3) {
      continue;
    }
    double min_x = 1e18, min_y = 1e18, max_x = -1e18, max_y = -1e18;
    for (const auto& p : *polygon) {
      min_x = std::min(min_x, p.x);
      min_y = std::min(min_y, p.y);
      max_x = std::max(max_x, p.x);
      max_y = std::max(max_y, p.y);
    }
    const double r = costmap.resolution;
    for (double y = min_y + r / 2; y <= max_y; y += r) {  // 칸 중심이 구역 안이면 막는다
      for (double x = min_x + r / 2; x <= max_x; x += r) {
        if (const auto cell = costmap.world_to_map(x, y); cell && inside(*polygon, x, y)) {
          costmap.set_cost(cell->first, cell->second, LETHAL_OBSTACLE);
          for (int k = 0; costmap.has_voxels() && k < costmap.z_voxels; ++k) {  // keepout 은 모든 높이
            costmap.set_voxel_cost(cell->first, cell->second, k, LETHAL_OBSTACLE);
          }
        }
      }
    }
  }
}

void CostmapNode::update_speed_limit(const srf_engine::msgs::MapMarkers& markers) {
  const auto pose = get_robot_pose();
  if (!pose) {
    return;
  }
  std::optional<double> limit;
  for (const auto& zone : markers.zones) {
    if (zone.kind != "speed") {
      continue;
    }
    const auto value = srf_map::marker_property_number(zone.properties, "speed_limit");
    const auto polygon = footprint_in(buffer_, zone, global_frame_.value());
    if (value && polygon && polygon->size() >= 3 && inside(*polygon, pose->x, pose->y)) {
      limit = limit ? std::min(*limit, *value) : *value;
    }
  }
  const double next = limit.value_or(0.0);  // 0 = 제한 없음 (Nav2 SpeedLimit 규약)
  if (next == last_speed_limit_) {
    return;
  }
  last_speed_limit_ = next;
  srf_nav::SpeedLimit message;
  message.header = srf_engine::msgs::Header{now(), global_frame_.value()};
  message.speed_limit = next;
  publish(speed_limit_topic_.value(), message, srf_engine::QOS_LATCHED);
}

void CostmapNode::publish_costmap() {
  const auto current = costmap();
  if (publishes(name() + "/costmap")) {
    srf_engine::msgs::OccupancyGrid message;
    if (current) {
      message = current->to_message(srf_engine::msgs::Header{now(), global_frame_.value()});
    } else {
      message.header = srf_engine::msgs::Header{now(), global_frame_.value()};
    }
    publish(name() + "/costmap", std::move(message), srf_engine::QOS_LATCHED);
  }
  if (current && current->has_voxels() && publishes(name() + "/costmap_voxels")) publish(name() + "/costmap_voxels", voxel_cloud(*current, global_frame_.value(), now()), srf_engine::QOS_LATCHED);
}

}  // namespace srf_nav
