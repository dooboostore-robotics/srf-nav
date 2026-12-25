#include "core/slam_model.hpp"

#include <stdexcept>

#include "srf_engine/qos.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/store.hpp"

namespace srf_nav::viz {

namespace msgs = srf_engine::msgs;

SlamModel::SlamModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store)
    : bus_(bus),
      slam_(store.topic<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      collision_(store.topic<msgs::String>("collision_status", srf_engine::QOS_LATCHED)) {}

std::string SlamModel::slam_status() const {
  const auto message = slam_.latest();
  return message && !message->data.empty() ? message->data : std::string("idle");
}

std::string SlamModel::collision_status() const {
  const auto message = collision_.latest();
  return message ? message->data : std::string();
}

srf_viz::core::Task<srf_viz::core::Unit> SlamModel::set_mapping(bool on) {
  return bus_.run([&context = bus_.node().context(), target = std::string(on ? "mapping" : "idle"), to = bus_.robots().target()] {  // 보는 로봇에게, 작업 스레드에서
    if (!context.services().call<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", msgs::String{target}, to).data) throw std::runtime_error(srf_viz::i18n::text("srf-nav.slam_model.the_robot_did_not_switch", target.c_str()));
  });
}

}  // namespace srf_nav::viz
