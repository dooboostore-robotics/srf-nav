#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_nav {

// 프론티어: 아는 빈 칸 중 모르는 칸과 맞닿은 칸들의 덩어리 (그 너머가 아직 안 본 곳).
struct Frontier {
  double x = 0.0;  // 목표로 쓸 칸 (덩어리 무게중심에서 가장 가까운 프론티어 칸, map 좌표)
  double y = 0.0;
  std::size_t size = 0;  // 칸 수
  double distance = 0.0;  // 로봇에서 직선 거리
};

// grid 에서 프론티어를 찾아 비용(가까움·큼) 순으로. min_size 칸보다 작은 덩어리는 버린다.
std::vector<Frontier> find_frontiers(const srf_engine::msgs::OccupancyGrid& grid, double robot_x, double robot_y,
                                     std::size_t min_size = 5);

// explore_lite(m-explore) 흉내: SLAM 이 만드는 map 에서 프론티어를 골라 navigate_to_pose 로 보내고,
// 프론티어가 없어질 때까지(또는 시간이 다 될 때까지) 반복한다. 못 간 목표는 블랙리스트에 넣는다.
// action: explore (goal String JSON {"max_seconds":300,"min_frontier":5} → feedback {"goal":[x,y],"frontiers":n,
//         "goals":k,"elapsed":s} → result {"ok":true,"reason":"complete|time|cancelled|no_map|no_tf","goals":k,"failed":f})
// 지금 상태는 explore_status 토픽 (latched String): idle · exploring [frontiers=n] · 끝난 까닭 (reason). 가던 목표를 남이 취소하거나 바꾸면 cancelled 로 끝난다
class FrontierExplorerNode final : public srf_engine::Node {
 public:
  explicit FrontierExplorerNode(srf_engine::Context& context, std::string name = "explore",
                            std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~FrontierExplorerNode() override;

  FrontierExplorerNode(const FrontierExplorerNode&) = delete;
  FrontierExplorerNode& operator=(const FrontierExplorerNode&) = delete;

 private:
  using Server = srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;
  using Handle = srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>;
  using NavClient = srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback,
                                 srf_nav::NavigateToPoseResult>;

  srf_engine::msgs::String execute(Handle& handle);
  std::optional<std::pair<double, double>> robot_xy();
  [[nodiscard]] bool blacklisted(double x, double y) const;

  srf_engine::Parameter<std::string> map_topic_;
  srf_engine::Parameter<std::string> global_frame_;
  srf_engine::Parameter<std::string> robot_frame_;
  srf_engine::Parameter<double> blacklist_radius_;
  srf_engine::Parameter<double> replan_period_;
  srf_engine::Parameter<double> goal_timeout_;

  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  std::unique_ptr<NavClient> nav_;
  std::unique_ptr<Server> server_;
  std::mutex mutex_;
  srf_engine::msgs::OccupancyGrid map_;
  bool map_seen_ = false;
  std::vector<std::pair<double, double>> blacklist_;
};

}  // namespace srf_nav
