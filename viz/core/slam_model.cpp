#include "core/slam_model.hpp"

#include <stdexcept>

#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/services/service_service.hpp"
#include "srf_viz/core/services/topic_service.hpp"

namespace srf_nav::viz {

namespace msgs = srf_engine::msgs;

SlamModel::SlamModel(srf_viz::core::TopicService& topics, srf_viz::core::ServiceService& services)
    : services_(services),
      slam_(topics.subscribe<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      collision_(topics.subscribe<msgs::String>("collision_status", srf_engine::QOS_LATCHED)) {}

std::string SlamModel::slam_status() const {
  const auto message = slam_.latest();
  return message && !message->data.empty() ? message->data : std::string("idle");
}

std::string SlamModel::collision_status() const {
  const auto message = collision_.latest();
  return message ? message->data : std::string();
}

srf_viz::core::Task<srf_viz::core::Unit> SlamModel::set_mapping(bool on) {
  const std::string target = on ? "mapping" : "idle";
  return services_.call_service<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", msgs::String{target}, [target](const msgs::Bool& done) {
    if (!done.data) throw std::runtime_error(srf_viz::i18n::text("srf-nav.slam_model.the_robot_did_not_switch", target.c_str()));
    return srf_viz::core::Unit{};
  });
}

}  // namespace srf_nav::viz
