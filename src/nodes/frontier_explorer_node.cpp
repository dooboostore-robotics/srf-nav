#include "srf_nav/nodes/frontier_explorer_node.hpp"

#include "srf_nav/codecs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <thread>

#include "srf_engine/math.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_nav {

namespace {

bool free_cell(std::int8_t v) { return v >= 0 && v < 50; }

}  // namespace

std::vector<Frontier> find_frontiers(const srf_engine::msgs::OccupancyGrid& grid, double robot_x, double robot_y,
                                     std::size_t min_size) {
  const int w = static_cast<int>(grid.info.width), h = static_cast<int>(grid.info.height);
  const double res = grid.info.resolution;
  if (w <= 0 || h <= 0 || res <= 0.0 || grid.data.size() != static_cast<std::size_t>(w) * h) return {};
  const auto at = [&](int x, int y) { return grid.data[static_cast<std::size_t>(y) * w + x]; };
  // 프론티어 칸: 빈 칸 + 4이웃 중 모르는 칸
  std::vector<std::uint8_t> frontier(grid.data.size(), 0);
  for (int y = 1; y + 1 < h; ++y) {
    for (int x = 1; x + 1 < w; ++x) {
      if (!free_cell(at(x, y))) continue;
      if (at(x + 1, y) == -1 || at(x - 1, y) == -1 || at(x, y + 1) == -1 || at(x, y - 1) == -1) {
        frontier[static_cast<std::size_t>(y) * w + x] = 1;
      }
    }
  }
  // 8이웃으로 덩어리 묶기
  const double yaw = srf_engine::math::yaw_of(grid.info.origin.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const auto world = [&](int x, int y) {
    const double lx = (x + 0.5) * res, ly = (y + 0.5) * res;
    return std::pair<double, double>{grid.info.origin.position.x + c * lx - s * ly,
                                     grid.info.origin.position.y + s * lx + c * ly};
  };
  std::vector<Frontier> out;
  std::vector<std::uint8_t> seen(grid.data.size(), 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t start = static_cast<std::size_t>(y) * w + x;
      if (!frontier[start] || seen[start]) continue;
      std::vector<std::pair<int, int>> cells;
      std::deque<std::pair<int, int>> queue{{x, y}};
      seen[start] = 1;
      while (!queue.empty()) {
        const auto [cx, cy] = queue.front();
        queue.pop_front();
        cells.emplace_back(cx, cy);
        for (int dy = -1; dy <= 1; ++dy)
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = cx + dx, ny = cy + dy;
            if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
            const std::size_t n = static_cast<std::size_t>(ny) * w + nx;
            if (frontier[n] && !seen[n]) {
              seen[n] = 1;
              queue.emplace_back(nx, ny);
            }
          }
      }
      if (cells.size() < min_size) continue;
      double mx = 0.0, my = 0.0;
      for (const auto& [cx, cy] : cells) {
        mx += cx;
        my += cy;
      }
      mx /= static_cast<double>(cells.size());
      my /= static_cast<double>(cells.size());
      const auto best = *std::min_element(cells.begin(), cells.end(), [&](const auto& a, const auto& b) {
        return std::hypot(a.first - mx, a.second - my) < std::hypot(b.first - mx, b.second - my);
      });
      const auto [gx, gy] = world(best.first, best.second);
      out.push_back({gx, gy, cells.size(), std::hypot(gx - robot_x, gy - robot_y)});
    }
  }
  // explore_lite 처럼: 가까울수록·클수록 먼저 (거리 m − 크기 칸 × 해상도)
  std::sort(out.begin(), out.end(), [&](const Frontier& a, const Frontier& b) {
    return a.distance - static_cast<double>(a.size) * res < b.distance - static_cast<double>(b.size) * res;
  });
  return out;
}

FrontierExplorerNode::FrontierExplorerNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      map_topic_(declare_parameter<std::string>("map_topic", "map", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      global_frame_(declare_parameter<std::string>("global_frame", "map")),
      robot_frame_(declare_parameter<std::string>("robot_base_frame", "base_footprint")),
      blacklist_radius_(declare_parameter<double>("blacklist_radius", 0.5, [](double v) { return v > 0.0; })),
      replan_period_(declare_parameter<double>("replan_period", 3.0, [](double v) { return v > 0.0; })),
      goal_timeout_(declare_parameter<double>("goal_timeout", 60.0, [](double v) { return v > 0.0; })) {
  register_codecs();  // so remote peers can send these goals / calls
  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  nav_ = std::make_unique<NavClient>(*this, srf_nav::NAVIGATE_TO_POSE_ACTION);
  subscribe<srf_engine::msgs::OccupancyGrid>(
      map_topic_.value(),
      [this](const srf_engine::msgs::OccupancyGrid& grid) {
        std::lock_guard<std::mutex> lock(mutex_);
        map_ = grid;
        map_seen_ = true;
      },
      srf_engine::QOS_LATCHED);
  publish("explore_status", srf_engine::msgs::String{"idle"}, srf_engine::QOS_LATCHED);  // 화면은 이것으로 이 노드가 있는 줄도 안다
  server_ = std::make_unique<Server>(*this, this->name(), [this](Handle& handle) { return execute(handle); });
  logger().info("FrontierExplorer: action=%s map=%s", this->name().c_str(), map_topic_.value().c_str());
}

FrontierExplorerNode::~FrontierExplorerNode() {
  server_.reset();
  shutdown();
}

std::optional<std::pair<double, double>> FrontierExplorerNode::robot_xy() {
  try {
    const auto t = tf_buffer_.lookup_transform(global_frame_.value(), robot_frame_.value(), now() - 0.05);
    return std::pair<double, double>{t.transform.translation.x, t.transform.translation.y};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool FrontierExplorerNode::blacklisted(double x, double y) const {
  return std::any_of(blacklist_.begin(), blacklist_.end(), [&](const auto& p) {
    return std::hypot(p.first - x, p.second - y) < blacklist_radius_.value();
  });
}

srf_engine::msgs::String FrontierExplorerNode::execute(Handle& handle) {
  const srf_engine::Json goal = srf_engine::Json::parse(handle.goal().data).value_or(srf_engine::Json::object());
  const double max_seconds = goal["max_seconds"].as_double(300.0);
  const auto min_frontier = static_cast<std::size_t>(goal["min_frontier"].as_int(5));
  blacklist_.clear();
  int goals = 0, failed = 0;
  double missing_since = -1.0;  // 지도·TF 를 못 읽기 시작한 때 (elapsed 기준)
  const auto started = std::chrono::steady_clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); };
  const auto result = [&](bool ok, const std::string& reason) {
    srf_engine::Json out = srf_engine::Json::object();
    out["ok"] = ok;
    out["reason"] = reason;
    out["goals"] = goals;
    out["failed"] = failed;
    out["elapsed"] = elapsed();
    publish("explore_status", srf_engine::msgs::String{reason}, srf_engine::QOS_LATCHED);
    return srf_engine::msgs::String{out.dump()};
  };
  publish("explore_status", srf_engine::msgs::String{"exploring"}, srf_engine::QOS_LATCHED);
  while (true) {
    if (handle.is_cancel_requested()) return result(false, "cancelled");
    if (elapsed() > max_seconds) return result(true, "time");
    srf_engine::msgs::OccupancyGrid grid;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!map_seen_) grid.info.width = 0;
      else grid = map_;
    }
    const auto robot = robot_xy();
    if (grid.info.width == 0 || !robot) {
      // 지도·TF 가 잠깐 없는 것은 기다린다. 연속 10초 없을 때만 포기
      if (missing_since < 0.0) missing_since = elapsed();
      if (elapsed() - missing_since > 10.0) return result(false, grid.info.width == 0 ? "no_map" : "no_tf");
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    missing_since = -1.0;
    std::vector<Frontier> frontiers;
    for (const auto& f : find_frontiers(grid, robot->first, robot->second, min_frontier)) {
      if (!blacklisted(f.x, f.y)) frontiers.push_back(f);
    }
    if (frontiers.empty()) return result(true, "complete");
    const Frontier target = frontiers.front();
    srf_engine::Json feedback = srf_engine::Json::object();
    feedback["goal"].push(target.x);
    feedback["goal"].push(target.y);
    feedback["frontiers"] = static_cast<std::int64_t>(frontiers.size());
    feedback["goals"] = goals;
    feedback["elapsed"] = elapsed();
    handle.publish_feedback(srf_engine::msgs::String{feedback.dump()});
    publish("explore_status", srf_engine::msgs::String{"exploring frontiers=" + std::to_string(frontiers.size())}, srf_engine::QOS_LATCHED);

    srf_nav::NavigateToPoseGoal nav_goal;
    nav_goal.pose.header = srf_engine::msgs::Header{now(), global_frame_.value()};
    nav_goal.pose.pose.position = {target.x, target.y, 0.0};
    nav_goal.pose.pose.orientation =
        srf_engine::math::from_yaw(std::atan2(target.y - robot->second, target.x - robot->first));
    ++goals;
    try {
      const auto nav = nav_->send_goal(nav_goal);
      // 가는 동안 지도가 바뀌어 목표가 더 이상 프론티어가 아니면 (이미 보였으면) 다음으로
      const auto goal_started = std::chrono::steady_clock::now();
      bool reached = false, gave_up = false;
      while (true) {
        auto outcome = nav->result(0.1);
        for (double waited = 0.1; waited < replan_period_.value() && outcome.status == srf_engine::GoalStatus::Accepted && !handle.is_cancel_requested(); waited += 0.1) outcome = nav->result(0.1);
        if (outcome.status != srf_engine::GoalStatus::Accepted) {
          const auto* nav_result = std::any_cast<srf_nav::NavigateToPoseResult>(&outcome.result);  // 못 간 것도 Succeeded + error_code 로 온다
          // 정지 단추가 취소했거나 사람이 다른 목표를 보냈다 (bt_navigator: NONE 에 까닭). 다음 곳으로 또 가지 않고 끝낸다
          if (outcome.status == srf_engine::GoalStatus::Canceled || (nav_result && nav_result->error_code == srf_nav::NavigateToPoseResult::NONE && !nav_result->error_msg.empty())) return result(false, "cancelled");
          reached = outcome.status == srf_engine::GoalStatus::Succeeded && nav_result && nav_result->error_code == srf_nav::NavigateToPoseResult::NONE;
          break;
        }
        if (handle.is_cancel_requested()) {
          nav_->cancel(nav->goal_id());
          return result(false, "cancelled");
        }
        srf_engine::msgs::OccupancyGrid now_grid;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          now_grid = map_;
        }
        const auto here = robot_xy().value_or(*robot);
        const auto still = find_frontiers(now_grid, here.first, here.second, min_frontier);
        const bool alive = std::any_of(still.begin(), still.end(), [&](const Frontier& f) {
          return std::hypot(f.x - target.x, f.y - target.y) < blacklist_radius_.value();
        });
        const double spent = std::chrono::duration<double>(std::chrono::steady_clock::now() - goal_started).count();
        if (!alive || spent > goal_timeout_.value()) {
          gave_up = spent > goal_timeout_.value();
          nav_->cancel(nav->goal_id());
          reached = !gave_up;
          break;
        }
      }
      if (!reached) {
        ++failed;
        blacklist_.emplace_back(target.x, target.y);
      } else {
        // 도착했는데 같은 프론티어가 남으면 (센서가 못 보는 곳) 다시 고르지 않게
        blacklist_.emplace_back(target.x, target.y);
      }
    } catch (const std::exception& error) {
      logger().warn("FrontierExplorer: navigate_to_pose failed: %s", error.what());
      ++failed;
      blacklist_.emplace_back(target.x, target.y);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  }
}

}  // namespace srf_nav
