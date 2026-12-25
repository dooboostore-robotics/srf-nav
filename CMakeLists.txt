cmake_minimum_required(VERSION 3.25)
project(srf_nav VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_nav_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_nav_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_tf::srf_tf (TF buffer, listener, broadcasters): from the parent project, or a srf-tf checkout next to this repo.
if(NOT TARGET srf_tf::srf_tf)
  set(SRF_TF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-tf" CACHE PATH "srf-tf checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_TF_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_TF_DIR} srf_tf_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_tf GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-tf.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_tf)
  endif()
endif()

# srf_map::srf_map (map files, map markers): from the parent project, or a srf-map checkout next to this repo.
if(NOT TARGET srf_map::srf_map)
  set(SRF_MAP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-map" CACHE PATH "srf-map checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_MAP_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_MAP_DIR} srf_map_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_map GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-map.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_map)
  endif()
endif()

option(SRF_NAV_BUILD_TESTS "Build srf_nav tests" ${_srf_nav_tests_default})

# Nav2-style stack (costmaps, planner / controller / behavior / BT navigator servers and their plugins),
# the standalone driving nodes (navigator, velocity_smoother, collision_monitor),
# frontier exploration and the wire codecs of the nav2 messages.
add_library(srf_nav STATIC
  src/codecs.cpp
  src/nodes/collision_monitor_node.cpp
  src/nodes/velocity_smoother_node.cpp
  src/nodes/navigator_node.cpp
  src/nodes/behavior_server_node.cpp
  src/nodes/bt_navigator_node.cpp
  src/controllers/controller_plugins.cpp
  src/nodes/controller_server_node.cpp
  src/controllers/dwb_local_planner.cpp
  src/controllers/mppi_controller.cpp
  src/controllers/regulated_pure_pursuit_controller.cpp
  src/controllers/rotation_shim_controller.cpp
  src/costmap/costmap.cpp
  src/nodes/costmap_node.cpp
  src/planners/global_planner.cpp
  src/planners/navfn_planner.cpp
  src/planners/planner_plugins.cpp
  src/nodes/planner_server_node.cpp
  src/planners/smac_planner_2d.cpp
  src/planners/smac_planner_hybrid.cpp
  src/planners/theta_star_planner.cpp
  src/nodes/frontier_explorer_node.cpp
)
add_library(srf_nav::srf_nav ALIAS srf_nav)
srf_engine_translations(srf_nav)  # artifacts/lang
target_include_directories(srf_nav PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_nav PUBLIC srf_engine::srf_engine srf_tf::srf_tf srf_map::srf_map)
# The codecs reuse srf-engine's field helpers (src/net/codecs/codec_util.hpp, header-only) so the bytes match the engine's.
get_target_property(_srf_nav_engine_dir srf_engine SOURCE_DIR)
target_include_directories(srf_nav PRIVATE ${_srf_nav_engine_dir}/src/net/codecs)
target_compile_options(srf_nav PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_NAV_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_nav_tests
    tests/test_nav2.cpp
    tests/test_nav2_concurrency.cpp
    tests/test_costmap_filters.cpp
    tests/test_nav_codecs.cpp
    tests/test_explore.cpp
    tests/test_nav_parameters.cpp
    tests/test_nav_3d.cpp
    tests/test_viz_map_image.cpp
    tests/test_viz_nav_text.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_nav_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests ${CMAKE_CURRENT_SOURCE_DIR}/viz/core)  # viz/core/map_image.hpp · nav_text.hpp (no Qt)
  target_link_libraries(srf_nav_tests PRIVATE srf_nav::srf_nav)
  target_compile_options(srf_nav_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_nav_tests COMMAND srf_nav_tests)
endif()

if(PROJECT_IS_TOP_LEVEL)
  # Standalone performance of the planners and controllers.
  add_executable(srf_nav2_bench benchmarks/nav2_bench.cpp)
  target_link_libraries(srf_nav2_bench PRIVATE srf_nav::srf_nav)
endif()

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before srf-nav).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)
