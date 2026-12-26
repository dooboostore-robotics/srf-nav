#pragma once

#include <string>

#include "srf_engine/util/json.hpp"

namespace srf_nav {

// planner_server · controller_server 의 플러그인 서비스 둘 (srf-cartographer 의 것과 같은 짝). 켤 때는 *_plugins · <id>.plugin 파라미터가 정하고, 목표가 planner_id · controller_id 를 적으면 그것이 먼저다.
//   <노드>/set_plugin   id ("Theta") 나 안 불러온 type ("dwb_core::DWBLocalPlanner") → {"ok": true} | {"ok": false, "error": "..."} — 실행 중에 바꾼다 (달리는 중에도)
//   <노드>/list_plugins → {"current": id, "loaded": [{"id", "type", "description"}], "available": [{"type", "description"}]}
template <class Plugins, class Registry>
std::string plugins_json(const Plugins& loaded, const Registry& registry, const std::string& current) {
  auto json = srf_engine::Json::object();
  json["current"] = current;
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

// 켤 때 부르지 않은 type 을 고르면 그때 불러온다: id = 클래스 이름 (DWBLocalPlanner), 파라미터는 <id>.* (안 적었으면 기본값)
inline std::string plugin_id(const std::string& type) {
  const auto colon = type.rfind(':');
  return colon == std::string::npos ? type : type.substr(colon + 1);
}

inline std::string set_plugin_reply(const std::string& error) {
  auto json = srf_engine::Json::object();
  json["ok"] = error.empty();
  if (!error.empty()) json["error"] = error;
  return json.dump();
}

}  // namespace srf_nav
