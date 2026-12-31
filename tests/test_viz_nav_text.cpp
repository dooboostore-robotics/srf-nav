// SLAM · Navigation 독의 글 규칙 (viz/core/nav_text.hpp, web SlamPlugin.ts · NavigationPlugin.ts 와 같다).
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

SRF_TEST(viz_nav_text_plugin_choice) {
  const auto choice = plugin_choice(R"({"current":"B","loaded":[{"id":"A","type":"x::P","description":"a"},{"id":"B","type":"x::B","description":"b"}],"available":[{"type":"x::P"},{"type":"y::Q"}]})");
  const std::vector<std::pair<std::string, std::string>> expected{{"A", "P (A)"}, {"B", "B"}, {"y::Q", "Q"}};
  CHECK(choice.options == expected);
  CHECK(choice.current == "B" && choice.description == "b");
  CHECK(plugin_choice("not json").options.empty());
  CHECK(plugin_choice(R"({"loaded":[{"id":"A","type":"x::P"}]})").current.empty());  // 옛 로봇
}
