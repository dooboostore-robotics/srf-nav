#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_nav {

// nav2 collision_monitor의 C++ 최소 버전.
//   cmd_vel_in을 라이다 점 + 로봇 주변 polygon/circle로 검사해 cmd_vel_out으로 낸다.
//   지도에 없는 장애물에도 반응하는 마지막 안전장치다.
class CollisionMonitorNode final : public srf_engine::Node {
 public:
  explicit CollisionMonitorNode(srf_engine::Context& context, std::string name = "collision_monitor",
                            std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~CollisionMonitorNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  CollisionMonitorNode(const CollisionMonitorNode&) = delete;
  CollisionMonitorNode& operator=(const CollisionMonitorNode&) = delete;

 public:
  enum class Action { Stop, Slowdown, Limit, Approach };

 private:

  struct Polygon {
    std::string name;
    std::string type = "polygon";
    std::vector<std::pair<double, double>> points;
    double radius = 0.3;
    Action action = Action::Stop;
    std::int64_t min_points = 4;
    double slowdown_ratio = 0.3;
    double linear_limit = 0.1;
    double angular_limit = 0.5;
    bool enabled = true;

    [[nodiscard]] bool contains(double x, double y) const;
    [[nodiscard]] bool hits(const std::vector<std::pair<double, double>>& points) const;
    [[nodiscard]] std::pair<double, double> apply(double linear, double angular,
                                                  const std::vector<std::pair<double, double>>& points) const;
  };

  // 다각형 손잡이: 서비스로 바꾸면 다음 검사부터 바로 (check 마다 snapshot 으로 읽는다)
  struct PolygonParams {
    std::string name;
    srf_engine::Parameter<std::string> type;
    srf_engine::Parameter<std::vector<double>> points;
    srf_engine::Parameter<double> radius;
    srf_engine::Parameter<std::string> action_type;
    srf_engine::Parameter<std::int64_t> min_points;
    srf_engine::Parameter<double> slowdown_ratio;
    srf_engine::Parameter<double> linear_limit;
    srf_engine::Parameter<double> angular_limit;
    srf_engine::Parameter<bool> enabled;

    [[nodiscard]] Polygon snapshot() const;
  };

  struct Observation {
    double stamp = 0.0;
    std::vector<std::pair<double, double>> points;
  };

  void on_scan(const std::string& source, const srf_engine::msgs::LaserScan& scan);
  void on_cmd_vel(const srf_engine::msgs::Twist& twist);
  void on_teleop(const srf_engine::msgs::Twist& twist);
  void on_enabled(bool enabled);
  // heading: 움직이는 방향 (몸 x 축에서, 옆으로도 가는 holonomic 명령). 0 이 아니면 관측 점을 그만큼 돌려 그 방향을 '앞' 으로 본다
  [[nodiscard]] std::pair<double, double> check(double linear, double angular, double heading = 0.0);
  void publish_status();

  srf_engine::Parameter<std::string> base_frame_id_;
  srf_engine::Parameter<std::string> cmd_vel_in_topic_;
  srf_engine::Parameter<std::string> cmd_vel_out_topic_;
  srf_engine::Parameter<std::string> teleop_topic_;
  srf_engine::Parameter<std::string> status_topic_;
  srf_engine::Parameter<double> source_timeout_;
  srf_engine::Parameter<double> teleop_timeout_;
  srf_engine::Parameter<double> max_observation_range_;
  srf_engine::Parameter<double> reverse_escape_ratio_;
  srf_engine::Parameter<double> rotation_clearance_;
  srf_engine::Parameter<double> rotation_escape_ratio_;
  srf_engine::Parameter<bool> slowdown_rotation_;  // false: 감속 다각형이 제자리 회전 속도는 줄이지 않는다
  srf_engine::Parameter<bool> enabled_;
  srf_engine::Parameter<bool> ignore_collision_during_teleop_;
  srf_engine::Parameter<std::vector<std::string>> ignore_topics_;  // "ignore_topics": 위 설명의 토픽들 (기본 없음). ignore_collision_during_teleop 이 켜져 있어야 한다.
  srf_engine::Parameter<std::vector<std::string>> polygon_names_;
  srf_engine::Parameter<std::vector<std::string>> observation_sources_;

  std::vector<PolygonParams> polygons_;
  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  mutable std::mutex mutex_;
  std::map<std::string, Observation> observations_;
  double last_teleop_ = -1e18;
  std::string state_;
  std::string last_status_;
  std::vector<srf_engine::Subscription<srf_engine::msgs::LaserScan>> scan_subscriptions_;
  srf_engine::Subscription<srf_engine::msgs::Twist> command_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Twist> teleop_subscription_;
  // 팔 작업의 마지막 접근처럼 느리고 일부러 가까이 가는 명령 (예: cmd_vel_vla). 이 토픽 명령이 오는 동안은 teleop 처럼 충돌 검사를 끈다.
  std::vector<srf_engine::Subscription<srf_engine::msgs::Twist>> ignore_subscriptions_;
};

}  // namespace srf_nav
