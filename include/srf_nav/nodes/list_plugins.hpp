#pragma once

#include <string>

#include "srf_engine/util/json.hpp"

namespace srf_nav {

// <노드>/list_plugins 서비스의 답 (controller_manager 의 list_controller_types 흉내). 고르기는 그대로 — *_plugins · <id>.plugin 파라미터, 목표의 planner_id · controller_id.
//   {"loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}
template <class Plugins, class Registry>
std::string plugins_json(const Plugins& loaded, const Registry& registry) {
  auto json = srf_engine::Json::object();
  json["loaded"] = srf_engine::Json::array();
  for (const auto& [id, plugin] : loaded) {
    auto item = srf_engine::Json::object();
    item["id"] = id;
    item["type"] = plugin->type();
    item["description"] = plugin->description();
    json["loaded"].push(std::move(item));
  }
  json["available"] = srf_engine::Json::array();
  for (const auto& name : registry.names()) {
    const auto plugin = registry.create(name);  // 설명만 읽고 버린다 (configure 전이라 가볍다)
    auto item = srf_engine::Json::object();
    item["type"] = name;
    item["description"] = plugin ? plugin->description() : std::string();
    json["available"].push(std::move(item));
  }
  return json.dump();
}

}  // namespace srf_nav
