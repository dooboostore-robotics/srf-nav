// SLAM · Navigation 독의 글 규칙 (viz/core/nav_text.hpp, web slam.js · navigation.js 와 같다).
#include <string>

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

SRF_TEST(viz_nav_text_plugins_text) {
  const std::string json = R"({"loaded":[{"id":"A","type":"x::P","description":"설명 a"},{"id":"B","type":"x::Q","description":"설명 b"}],"available":[{"type":"x::P"},{"type":"Q"}]})";
  CHECK(plugins_text(json, true) == "A (설명 a) · all: A, B · available: P, Q");
  CHECK(plugins_text(json, false) == "A: 설명 a, B: 설명 b · available: P, Q");
  CHECK(plugins_text("not json", true) == "-");
  CHECK(plugins_text(R"({"loaded":[]})", false) == "-");
}
