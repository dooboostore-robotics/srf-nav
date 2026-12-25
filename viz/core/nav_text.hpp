#pragma once

// SLAM · Navigation 독의 Qt 와 상관없는 글 규칙 (web slam.js · navigation.js 와 같다). 시험: tests/test_viz_nav_text.cpp
#include <optional>
#include <string>

#include "srf_engine/util/json.hpp"
#include "srf_engine/util/i18n.hpp"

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

// <노드>/list_plugins 의 JSON → 한 줄 (web navigation.js 와 같다). 읽지 못하거나 비면 "-"
//   planner: "첫 id (설명) — 목록: id, …" (planner_id 를 비운 목표는 이름 순 첫 플러그인) · controller: "id: 설명, …". 뒤에 " · 쓸 수 있는: 클래스, …"
inline std::string plugins_text(const std::string& json, bool planner) {
  const auto parsed = srf_engine::Json::parse(json);
  if (!parsed || (*parsed)["loaded"].as_array().empty()) return "-";
  const auto& loaded = (*parsed)["loaded"].as_array();
  std::string text, ids, all;
  for (const auto& item : loaded) ids += (ids.empty() ? "" : ", ") + item["id"].as_string();
  if (planner) {
    text = loaded.front()["id"].as_string() + " (" + srf_engine::i18n::tr(loaded.front()["description"].as_string().c_str()) + ") · " + srf_engine::i18n::text("srf-nav.common.all", ids.c_str());
  } else {
    for (const auto& item : loaded) text += (text.empty() ? "" : ", ") + item["id"].as_string() + ": " + srf_engine::i18n::tr(item["description"].as_string().c_str());
  }
  for (const auto& item : (*parsed)["available"].as_array()) {
    const std::string type = item["type"].as_string();
    all += (all.empty() ? "" : ", ") + type.substr(type.rfind(':') == std::string::npos ? 0 : type.rfind(':') + 1);
  }
  return all.empty() ? text : text + " · " + srf_engine::i18n::text("srf-nav.common.available", all.c_str());
}

}  // namespace srf_nav::viz
