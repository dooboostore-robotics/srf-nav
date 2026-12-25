#pragma once

// SLAM · Navigation 독의 Qt 와 상관없는 글 규칙 (web slam.js · navigation.js 와 같다). 시험: tests/test_viz_nav_text.cpp
#include <ctime>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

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

// web 저장 기본 이름: map_ + UTC ISO 앞 16자에서 ':' · 'T' 를 뺀 것 (map_2026-12-211530)
inline std::string default_map_name(std::time_t now) {
  std::tm utc{};
  gmtime_r(&now, &utc);
  char text[32];
  std::strftime(text, sizeof(text), "map_%Y-%m-%d%H%M", &utc);
  return text;
}

// 복사해 올 지도의 기본 이름: 원본 이름 그대로, 이 로봇에 이미 있으면 -2, -3 …
inline std::string suggest_copy_name(const std::string& name, const std::vector<std::string>& mine) {
  const auto taken = [&](const std::string& candidate) {
    for (const auto& item : mine) if (item == candidate) return true;
    return false;
  };
  std::string candidate = name;
  for (int n = 2; !name.empty() && taken(candidate); ++n) candidate = name + "-" + std::to_string(n);
  return candidate;
}

// map_list 의 지도 하나. origin = 처음 만들 때 정해 안 바뀐다, id = 고칠 때마다 새로 (id 없는 지도는 둘 다 "")
struct MapEntry {
  std::string name, origin, id;
  bool operator==(const MapEntry&) const = default;
};

// map_list (JSON [{name, origin, id}, ...]) → 지도들. 읽지 못하면 빈 목록
inline std::vector<MapEntry> map_entries(const std::string& json) {
  std::vector<MapEntry> maps;
  const auto parsed = srf_engine::Json::parse(json);
  if (!parsed || !parsed->is_array()) return maps;
  for (const auto& item : parsed->as_array()) {
    if (!item["name"].as_string().empty()) maps.push_back({item["name"].as_string(), item["origin"].as_string(), item["id"].as_string()});
  }
  return maps;
}

// 지도 하나의 꼬리표. 짧게 " · 1a2b3c/4d5e6f", 길게 " · origin 1a2b3c · id 4d5e6f". 그 지도가 없거나 id 가 없으면 ""
inline std::string map_id_text(const std::vector<MapEntry>& maps, const std::string& name, bool long_form) {
  for (const auto& map : maps) {
    if (map.name != name || map.id.empty()) continue;
    const std::string id = map.id.substr(0, 6), origin = map.origin.substr(0, 6);
    return long_form ? " · origin " + origin + " · id " + id : " · " + origin + "/" + id;
  }
  return {};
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
    text = loaded.front()["id"].as_string() + " (" + srf_engine::i18n::tr(loaded.front()["description"].as_string().c_str()) + ") · " + srf_engine::i18n::text("all: %s", ids.c_str());
  } else {
    for (const auto& item : loaded) text += (text.empty() ? "" : ", ") + item["id"].as_string() + ": " + srf_engine::i18n::tr(item["description"].as_string().c_str());
  }
  for (const auto& item : (*parsed)["available"].as_array()) {
    const std::string type = item["type"].as_string();
    all += (all.empty() ? "" : ", ") + type.substr(type.rfind(':') == std::string::npos ? 0 : type.rfind(':') + 1);
  }
  return all.empty() ? text : text + " · " + srf_engine::i18n::text("available: %s", all.c_str());
}

}  // namespace srf_nav::viz
