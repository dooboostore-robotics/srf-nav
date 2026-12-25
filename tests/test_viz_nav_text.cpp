// SLAM · Navigation 독의 글 규칙 (viz/core/nav_text.hpp, web slam.js · navigation.js 와 같다).
#include <string>
#include <vector>

#include "nav_text.hpp"
#include "test_framework.hpp"

using namespace srf_nav::viz;

SRF_TEST(viz_nav_text_collision_enabled) {
  CHECK(collision_enabled("enabled") == true);
  CHECK(collision_enabled("enabled | stop: front") == true);
  CHECK(collision_enabled("disabled") == false);
  CHECK(collision_enabled("polygons=2 enabled=0") == false);  // web 꼴
  CHECK(collision_enabled("enabled=1") == true);
  CHECK(!collision_enabled("").has_value());
  CHECK(!collision_enabled("starting").has_value());
}

SRF_TEST(viz_nav_text_default_map_name_is_web_format) {
  CHECK(default_map_name(0) == "map_1970-01-010000");
  CHECK(default_map_name(1798212600) == "map_2026-12-251530");  // 2026-12-25T15:30Z
}

SRF_TEST(viz_nav_text_suggest_copy_name) {
  CHECK(suggest_copy_name("office", {}) == "office");
  CHECK(suggest_copy_name("office", {"office", "office-2"}) == "office-3");
  CHECK(suggest_copy_name("", {""}).empty());
}

SRF_TEST(viz_nav_text_map_entries_and_id_text) {
  const auto maps = map_entries(R"([{"name":"bare","origin":"","id":""},{"name":"office","origin":"abcdef123456","id":"0123456789"}])");
  CHECK((maps == std::vector<MapEntry>{{"bare", "", ""}, {"office", "abcdef123456", "0123456789"}}));
  CHECK(map_id_text(maps, "office", false) == " · abcdef/012345");
  CHECK(map_id_text(maps, "office", true) == " · origin abcdef · id 012345");
  CHECK(map_id_text(maps, "bare", false).empty());
  CHECK(map_id_text(maps, "none", false).empty());
  CHECK(map_entries("not json").empty());
  CHECK(map_entries("office\nlab").empty());  // 옛 줄 형식은 읽지 않는다
}

SRF_TEST(viz_nav_text_plugins_text) {
  const std::string json = R"({"loaded":[{"id":"A","type":"x::P","description":"설명 a"},{"id":"B","type":"x::Q","description":"설명 b"}],"available":[{"type":"x::P"},{"type":"Q"}]})";
  CHECK(plugins_text(json, true) == "A (설명 a) · all: A, B · available: P, Q");
  CHECK(plugins_text(json, false) == "A: 설명 a, B: 설명 b · available: P, Q");
  CHECK(plugins_text("not json", true) == "-");
  CHECK(plugins_text(R"({"loaded":[]})", false) == "-");
}
