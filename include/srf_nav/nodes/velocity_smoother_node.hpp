#pragma once

#include <map>
#include <mutex>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace srf_nav {

// nav2 velocity_smoother의 최소 버전.
// cmd_vel 입력을 가속도 한계로 부드럽게 만들고 cmd_vel_out으로 낸다.
// twist_mux와 collision_monitor 사이에 둔다.
// 축마다 (linear.x · linear.y · linear.z · angular.z) 속도 · 가속 한계를 따로 둔다 — 옆 (holonomic) · 위아래 (드론) 도 그대로 지나간다.
//   y · z 한계의 기본값은 켤 때의 x 한계와 같다. 지상 로봇은 y · z 에 0 이 들어오니 0 이 나간다 (예전과 같다).
class VelocitySmootherNode final : public srf_engine::Node {
 public:
  ~VelocitySmootherNode() override;
  explicit VelocitySmootherNode(srf_engine::Context& context, std::string name = "velocity_smoother",
                            std::map<std::string, srf_engine::ParamValue> parameters = {});

 private:
  void on_cmd_vel(const srf_engine::msgs::Twist& message);
  void tick();

  srf_engine::Parameter<std::string> cmd_vel_in_topic_;
  srf_engine::Parameter<std::string> cmd_vel_out_topic_;
  srf_engine::Parameter<double> max_linear_accel_;
  srf_engine::Parameter<double> max_angular_accel_;
  srf_engine::Parameter<double> max_linear_speed_;
  srf_engine::Parameter<double> max_angular_speed_;
  srf_engine::Parameter<double> max_linear_accel_y_;
  srf_engine::Parameter<double> max_linear_speed_y_;
  srf_engine::Parameter<double> max_linear_accel_z_;
  srf_engine::Parameter<double> max_linear_speed_z_;
  srf_engine::Parameter<double> frequency_;
  srf_engine::Parameter<double> input_timeout_;

  std::mutex mutex_;
  double target_linear_ = 0.0;
  double target_angular_ = 0.0;
  double output_linear_ = 0.0;
  double output_angular_ = 0.0;
  double target_y_ = 0.0;
  double target_z_ = 0.0;
  double output_y_ = 0.0;
  double output_z_ = 0.0;
  double last_input_ = -1e18;
  double last_tick_ = -1.0;
  srf_engine::Subscription<srf_engine::msgs::Twist> subscription_;
  srf_engine::Timer timer_;
};

}  // namespace srf_nav
