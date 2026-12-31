#pragma once

// SLAM · Navigation 독의 Qt 와 상관없는 글 규칙 (web SlamPlugin.ts · NavigationPlugin.ts 와 같다). 시험: tests/test_viz_nav_text.cpp
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/util/json.hpp"

namespace srf_nav::viz {

// collision_status: web 은 "enabled=0|1" 을 찾는다. collision_monitor_node 는 "enabled" · "disabled | <상태>" 를 낸다 — 둘 다 읽는다. 모르면 nullopt
inline std::optional<bool> collision_enabled(const std::string& text) {
  if (const auto at = text.find("enabled="); at != std::string::npos && at + 8 < text.size() &&
                                             (text[at + 8] == '0' || text[at + 8] == '1')) {
    return text[at + 8] == '1';
  }
  if (text.rfind("disabled", 0) == 0) return false;
  if (text.rfind("enabled", 0) == 0) return true;
  return std::nullopt;
}

// <노드>/list_plugins 의 JSON → 고르는 칸 (web ServerPluginChoice.ts 와 같다). 불러온 것은 id 로, 안 불러온 것은 type 으로 고른다
struct PluginChoice {
  std::vector<std::pair<std::string, std::string>> options;  // set_plugin 에 줄 글 · 보일 글
  std::string current;       // 지금 쓰는 id. 비었으면 못 바꾼다 (set_plugin 이 없는 옛 App)
  std::string description;   // 지금 것의 설명 (번역 전)
};
inline PluginChoice plugin_choice(const std::string& json) {
  const auto parsed = srf_engine::Json::parse(json).value_or(srf_engine::Json::object());
  const auto shorten = [](const std::string& type) { return type.substr(type.rfind(':') == std::string::npos ? 0 : type.rfind(':') + 1); };
  PluginChoice out;
  out.current = parsed["current"].as_string();
  std::set<std::string> types;
  for (const auto& item : parsed["loaded"].as_array()) {
    const std::string id = item["id"].as_string(), type = item["type"].as_string(), name = shorten(type);
    types.insert(type);
    out.options.emplace_back(id, name == id ? id : name + " (" + id + ")");
    if (id == out.current) out.description = item["description"].as_string();
  }
  for (const auto& item : parsed["available"].as_array())
    if (const std::string type = item["type"].as_string(); types.count(type) == 0) out.options.emplace_back(type, shorten(type));
  return out;
}

}  // namespace srf_nav::viz
