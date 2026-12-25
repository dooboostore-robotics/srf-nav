# Viewer plugins (core · Qt · web · terminal). Each library is built only where its srf-viz target and srf_nav::srf_nav exist, so this folder
# can be added from srf-nav's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-nav>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
#
# core/  — Qt · 웹 · 터미널이 같이 쓰는 화면과 상관없는 모델 · 글 규칙 (srf_nav::viz_core)
# qt/    — Qt 패널 (srf_nav::viz_qt)   web/ — 웹 패널 (srf_nav::viz_web)   tui/ — 터미널 화면 (srf_nav::viz_tui)   tests/ — 시험
if(TARGET srf_map::srf_map)  # the SLAM panel and the map editor use srf-map's viz: added here whatever order the app adds the two in
  get_target_property(_srf_nav_viz_map_dir srf_map SOURCE_DIR)
  add_subdirectory(${_srf_nav_viz_map_dir}/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_map_viz)
endif()

if(TARGET srf_viz::core AND TARGET srf_nav::srf_nav AND NOT TARGET srf_nav_viz_core)
  add_library(srf_nav_viz_core STATIC core/nav_actions.cpp core/navigation_model.cpp core/slam_model.cpp)
  add_library(srf_nav::viz_core ALIAS srf_nav_viz_core)
  target_include_directories(srf_nav_viz_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(srf_nav_viz_core PUBLIC srf_viz::core srf_map::viz_core srf_nav::srf_nav)
  target_compile_options(srf_nav_viz_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::qt AND TARGET srf_nav_viz_core AND TARGET srf_nav::srf_nav AND NOT TARGET srf_nav_viz_qt)
  add_library(srf_nav_viz_qt STATIC qt/navigation_plugin.cpp qt/slam_plugin.cpp qt/mapeditor_plugin.cpp)
  add_library(srf_nav::viz_qt ALIAS srf_nav_viz_qt)
  set_target_properties(srf_nav_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_nav_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_nav_viz_qt PUBLIC srf_viz::qt srf_map::viz_qt srf_nav::viz_core srf_nav::srf_nav)
  target_compile_options(srf_nav_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::web AND TARGET srf_nav_viz_core AND TARGET srf_nav::srf_nav AND NOT TARGET srf_nav_viz_web)
  add_library(srf_nav_viz_web STATIC web/srf_nav_web_plugins.cpp)
  add_library(srf_nav::viz_web ALIAS srf_nav_viz_web)
  target_include_directories(srf_nav_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(srf_nav_viz_web PUBLIC srf_viz::web srf_map::viz_web srf_nav::viz_core srf_nav::srf_nav)
  target_compile_definitions(srf_nav_viz_web PRIVATE SRF_NAV_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
  target_compile_options(srf_nav_viz_web PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::tui AND TARGET srf_nav_viz_core AND NOT TARGET srf_nav_viz_tui)
  add_library(srf_nav_viz_tui STATIC tui/navigation_page.cpp tui/navigation_plugin.cpp tui/slam_page.cpp tui/slam_plugin.cpp)
  add_library(srf_nav::viz_tui ALIAS srf_nav_viz_tui)
  target_link_libraries(srf_nav_viz_tui PUBLIC srf_nav::viz_core srf_viz::tui)
  target_compile_options(srf_nav_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
  if(SRF_NAV_BUILD_TESTS)
    get_target_property(_srf_nav_viz_engine_dir srf_engine SOURCE_DIR)  # 엔진 시험 틀 (srf-engine/tests)
    add_executable(srf_nav_viz_tests tests/test_navigation.cpp tests/test_slam.cpp ${_srf_nav_viz_engine_dir}/tests/test_main.cpp)
    target_include_directories(srf_nav_viz_tests PRIVATE ${_srf_nav_viz_engine_dir}/tests)
    target_link_libraries(srf_nav_viz_tests PRIVATE srf_nav::viz_tui)
    target_compile_options(srf_nav_viz_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME srf_nav_viz_tests COMMAND srf_nav_viz_tests)
  endif()
endif()

srf_engine_translations(srf_nav_viz_core srf_nav_viz_qt srf_nav_viz_web)  # ../artifacts/lang
