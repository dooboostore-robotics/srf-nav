#include "srf_nav/nodes/velocity_smoother_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_engine/qos.hpp"

namespace srf_nav {

namespace {
double approach(double current, double target, double max_delta) {
  const double delta = target - current;
  if (std::abs(delta) <= max_delta) {
    return target;
  }
  return current + std::copysign(max_delta, delta);
}
}  // namespace

VelocitySmootherNode::VelocitySmootherNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      cmd_vel_in_topic_(declare_parameter<std::string>("cmd_vel_in_topic", "cmd_vel_mux", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})),
      cmd_vel_out_topic_(declare_parameter<std::string>("cmd_vel_out_topic", "cmd_vel_smoothed")),
      max_linear_accel_(declare_parameter<double>("max_linear_accel", 0.5,
                                                 [](double value) { return value > 0.0; })),
      max_angular_accel_(declare_parameter<double>("max_angular_accel", 2.0,
                                                  [](double value) { return value > 0.0; })),
      max_linear_speed_(declare_parameter<double>("max_linear_speed", 0.26,
                                                  [](double value) { return value > 0.0; })),
      max_angular_speed_(declare_parameter<double>("max_angular_speed", 1.82,
                                                   [](double value) { return value > 0.0; })),
      // 서비스로 바꾸면 타이머를 새 주기로 다시 만든다 (dt 는 실제 박자 사이 시간이라 따라간다)
      frequency_(declare_parameter<double>("frequency", 50.0, [](double value) { return value > 0.0; },
                                           [this](double rate) {
                                             timer_.cancel();
                                             timer_ = create_timer(1.0 / rate, [this] { tick(); });
                                           })),
      input_timeout_(declare_parameter<double>("input_timeout", 0.5, [](double value) { return value > 0.0; })) {
  switch_topic(cmd_vel_out_topic_.value(), {.parameter = "enable_cmd_vel", .warning = "what comes after gets no commands and the robot stands"});
  const auto positive = [](double value) { return value > 0.0; };
  max_linear_accel_y_ = declare_parameter<double>("max_linear_accel_y", max_linear_accel_.value(), positive);
  max_linear_speed_y_ = declare_parameter<double>("max_linear_speed_y", max_linear_speed_.value(), positive);
  max_linear_accel_z_ = declare_parameter<double>("max_linear_accel_z", max_linear_accel_.value(), positive);
  max_linear_speed_z_ = declare_parameter<double>("max_linear_speed_z", max_linear_speed_.value(), positive);
  subscription_ = subscribe<srf_engine::msgs::Twist>(
      cmd_vel_in_topic_.value(), [this](const srf_engine::msgs::Twist& message) { on_cmd_vel(message); }, srf_engine::QOS_COMMAND);
  timer_ = create_timer(1.0 / frequency_.value(), [this] { tick(); });
  logger().info("VelocitySmoother: in=%s out=%s accel=%.2f/%.2f speed=%.2f/%.2f",
                cmd_vel_in_topic_.value().c_str(), cmd_vel_out_topic_.value().c_str(),
                max_linear_accel_.value(), max_angular_accel_.value(), max_linear_speed_.value(),
                max_angular_speed_.value());
}

VelocitySmootherNode::~VelocitySmootherNode() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

void VelocitySmootherNode::on_cmd_vel(const srf_engine::msgs::Twist& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  target_linear_ = std::clamp(message.linear.x, -max_linear_speed_.value(), max_linear_speed_.value());
  target_angular_ = std::clamp(message.angular.z, -max_angular_speed_.value(), max_angular_speed_.value());
  target_y_ = std::clamp(message.linear.y, -max_linear_speed_y_.value(), max_linear_speed_y_.value());
  target_z_ = std::clamp(message.linear.z, -max_linear_speed_z_.value(), max_linear_speed_z_.value());
  last_input_ = now();
}

void VelocitySmootherNode::tick() {
  const double current = now();
  double dt = last_tick_ < 0.0 ? 1.0 / frequency_.value() : current - last_tick_;
  last_tick_ = current;
  dt = std::clamp(dt, 0.0, 0.2);

  std::lock_guard<std::mutex> lock(mutex_);
  if (current - last_input_ > input_timeout_.value()) {
    target_linear_ = 0.0;
    target_angular_ = 0.0;
    target_y_ = 0.0;
    target_z_ = 0.0;
  }
  output_linear_ = approach(output_linear_, target_linear_, max_linear_accel_.value() * dt);
  output_angular_ = approach(output_angular_, target_angular_, max_angular_accel_.value() * dt);
  if (std::abs(output_linear_) < 1e-4 && target_linear_ == 0.0) {
    output_linear_ = 0.0;
  }
  if (std::abs(output_angular_) < 1e-4 && target_angular_ == 0.0) {
    output_angular_ = 0.0;
  }
  output_y_ = approach(output_y_, target_y_, max_linear_accel_y_.value() * dt);
  output_z_ = approach(output_z_, target_z_, max_linear_accel_z_.value() * dt);
  if (std::abs(output_y_) < 1e-4 && target_y_ == 0.0) {
    output_y_ = 0.0;
  }
  if (std::abs(output_z_) < 1e-4 && target_z_ == 0.0) {
    output_z_ = 0.0;
  }
  srf_engine::msgs::Twist output;
  output.linear.x = output_linear_;
  output.linear.y = output_y_;
  output.linear.z = output_z_;
  output.angular.z = output_angular_;
  publish(cmd_vel_out_topic_.value(), output, srf_engine::QOS_CMD_VEL);
}

}  // namespace srf_nav
