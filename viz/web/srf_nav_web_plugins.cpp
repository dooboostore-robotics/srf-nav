#include "srf_nav_web_plugins.hpp"

#include <any>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/web/context_link.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace srf_nav::viz {

namespace {

using srf_viz::web::WebRpc;

using NavClient = srf_engine::ActionClient<NavigateToPoseGoal,
                               NavigateToPoseFeedback,
                               NavigateToPoseResult>;
using ThroughClient = srf_engine::ActionClient<NavigateThroughPosesGoal,
                                   NavigateThroughPosesFeedback,
                                   NavigateThroughPosesResult>;
using PathClient = srf_engine::ActionClient<ComputePathToPoseGoal,
                                ComputePathToPoseFeedback,
                                ComputePathToPoseResult>;
using PathThroughClient = srf_engine::ActionClient<ComputePathThroughPosesGoal,
                                       ComputePathThroughPosesFeedback,
                                       ComputePathThroughPosesResult>;

struct NavState {
  explicit NavState(srf_engine::Context& context)
      : navigate(std::make_shared<NavClient>(context, NAVIGATE_TO_POSE_ACTION)),
        through(std::make_shared<ThroughClient>(context,
                                                NAVIGATE_THROUGH_POSES_ACTION)),
        path(std::make_shared<PathClient>(context, COMPUTE_PATH_TO_POSE_ACTION)),
        path_through(std::make_shared<PathThroughClient>(
            context, COMPUTE_PATH_THROUGH_POSES_ACTION)) {}

  std::shared_ptr<NavClient> navigate;
  std::shared_ptr<ThroughClient> through;
  std::shared_ptr<PathClient> path;
  std::shared_ptr<PathThroughClient> path_through;
};

srf_engine::msgs::PoseStamped pose_from_json(const srf_engine::Json& point, double stamp, const std::string& frame) {
  const double yaw = point["yaw"].as_double(0.0);
  srf_engine::msgs::PoseStamped pose;
  pose.header = srf_engine::msgs::Header{stamp, frame};
  pose.pose.position = {point["x"].as_double(), point["y"].as_double(), point["z"].as_double(0.0)};  // z: 3D 탭에서 찍은 목표 (없으면 0 = 2D 목표)
  pose.pose.orientation = {0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0)};
  return pose;
}

std::vector<srf_engine::msgs::PoseStamped> poses_from_json(const srf_engine::Json& params, double stamp,
                                               const std::string& frame) {
  std::vector<srf_engine::msgs::PoseStamped> poses;
  for (const auto& point : params["poses"].as_array()) {
    poses.push_back(pose_from_json(point, stamp, frame));
  }
  return poses;
}

// 남은 거리를 화면에. bt_navigator 는 초에 100 번까지 말한다: 화면에는 5 번이면 된다
template <class Feedback>
auto distance_to(const WebRpc::Feedback& feedback) {
  return [feedback, next = std::chrono::steady_clock::time_point{}](const Feedback& now) mutable {
    const auto time = std::chrono::steady_clock::now();
    if (time < next) return;
    next = time + std::chrono::milliseconds(200);
    srf_engine::Json json = srf_engine::Json::object();
    json["distance_remaining"] = now.distance_remaining;
    feedback(json);
  };
}

// 받아들였는지와 끝. 안 됐으면 까닭을 던진다. 취소와 새 목표로 바뀐 것은 실패가 아니다
template <class Result, class Handle>
WebRpc::Goal goal_of(const std::shared_ptr<Handle>& handle) {
  srf_engine::Json answer = srf_engine::Json::object();
  answer["accepted"] = handle->accepted();
  if (!handle->accepted()) return {answer, {}};
  answer["goal_id"] = handle->goal_id();
  return {answer, [handle]() -> std::optional<srf_engine::Json> {
    using srf_engine::GoalStatus;
    const auto end = handle->result(0.0);
    if (end.status == GoalStatus::Accepted) return std::nullopt;
    const auto* result = std::any_cast<Result>(&end.result);
    if (end.status != GoalStatus::Canceled && (result == nullptr || result->error_code != Result::NONE))
      throw std::runtime_error(result != nullptr && !result->error_msg.empty() ? srf_viz::i18n::received(result->error_msg) : srf_viz::tr("srf-nav.common.goal_without_result"));
    srf_engine::Json json = srf_engine::Json::object();
    json["message"] = result != nullptr ? srf_viz::i18n::received(result->error_msg) : "";  // 가지 않았는데 실패도 아니다: 취소했다, 새 목표가 왔다
    return json;
  }};
}

WebRpc::Goal no_waypoints() {
  srf_engine::Json answer = srf_engine::Json::object();
  answer["accepted"] = false;
  answer["error"] = srf_viz::tr("srf-nav.common.no_waypoints");
  return {answer, {}};
}

// nav/*: the nav2 actions (moved from srf-viz's core RPCs; same names and parameters).
void add_navigation_rpc(WebRpc& rpc, srf_engine::Context& context) {
  auto nav = std::make_shared<NavState>(context);

  rpc.add_action("nav/navigate_to_pose", [nav, &context](const srf_engine::Json& params, const WebRpc::Feedback& feedback) {
    const auto pose = pose_from_json(params, context.now(), params["frame"].as_string("map"));
    return goal_of<NavigateToPoseResult>(nav->navigate->send_goal(NavigateToPoseGoal{pose, ""}, distance_to<NavigateToPoseFeedback>(feedback)));  // 가던 목표 (경유점 포함) 는 bt_navigator 가 새것으로 바꾼다
  });

  rpc.add_action("nav/compute_path_to_pose", [nav, &context](const srf_engine::Json& params, const WebRpc::Feedback&) {
    const auto pose = pose_from_json(params, context.now(), params["frame"].as_string("map"));
    return goal_of<ComputePathToPoseResult>(nav->path->send_goal(ComputePathToPoseGoal{pose, {}, "", false}));
  });

  rpc.add_action("nav/navigate_through_poses", [nav, &context](const srf_engine::Json& params, const WebRpc::Feedback& feedback) {
    const auto poses = poses_from_json(params, context.now(), params["frame"].as_string("map"));
    if (poses.empty()) return no_waypoints();
    return goal_of<NavigateThroughPosesResult>(nav->through->send_goal(NavigateThroughPosesGoal{poses, ""}, distance_to<NavigateThroughPosesFeedback>(feedback)));
  });

  rpc.add_action("nav/compute_path_through_poses", [nav, &context](const srf_engine::Json& params, const WebRpc::Feedback&) {
    const auto poses = poses_from_json(params, context.now(), params["frame"].as_string("map"));
    if (poses.empty()) return no_waypoints();
    return goal_of<ComputePathThroughPosesResult>(nav->path_through->send_goal(ComputePathThroughPosesGoal{poses, {}, "", false}));
  });

  // 요청의 app (대상 로봇) 의 이동 목표를 모두 — 누가 보냈든 정지 버튼이면 선다
  rpc.add_action_cancel("nav/cancel", [nav](const srf_engine::Json&) {
    const bool single = nav->navigate->cancel_all_goals();
    const bool canceled = nav->through->cancel_all_goals() || single;
    try {
      nav->path_through->send_goal(ComputePathThroughPosesGoal{});  // 목표 0 개 = 미리보기 경로도 지운다
    } catch (const std::exception&) {  // planner_server 가 없는 App: 지울 경로도 없다
    }
    srf_engine::Json result = srf_engine::Json::object();
    result["ok"] = true;
    result["canceled"] = canceled;
    return result;
  });

  // planner_server · controller_server 의 플러그인 목록 ({node}): 그 노드의 list_plugins 서비스 JSON 그대로
  rpc.add_query_service("nav/list_plugins", [&context](const srf_engine::Json& params) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(
        params["node"].as_string() + "/list_plugins", srf_engine::msgs::String{});
    return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
  });

  // 그 노드의 플러그인 바꾸기 ({node, plugin: id 나 type}): set_plugin 서비스의 답 {ok, error} 그대로
  rpc.add_service("nav/set_plugin", [&context](const srf_engine::Json& params) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(
        params["node"].as_string() + "/set_plugin", srf_engine::msgs::String{params["plugin"].as_string()});
    return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
  });
}

// 패널 · 표시가 읽는 토픽 (srf-viz 코어의 기본 중계 목록에서 옮겨 왔다)
void add_navigation_topics(srf_viz::web::VizWebHost& host) {
  using srf_engine::net::Kind;
  host.add_topic({"global_costmap/costmap", Kind::Grid, srf_engine::QOS_LATCHED});
  host.add_topic({"local_costmap/costmap", Kind::Grid, srf_engine::QOS_LATCHED});
  host.add_topic({"plan", Kind::Path, srf_engine::QOS_LATCHED});
  host.add_topic({"local_plan", Kind::Path, srf_engine::QOS_SENSOR_DATA});
  host.add_topic({"goal_status", Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"slam_status", Kind::String, srf_engine::QOS_LATCHED});
}

}  // namespace

NavigationWebPlugin::NavigationWebPlugin() : VizWebPlugin({"navigation", "srf-nav.common.navigation", "/srf_nav.js"}) {}

void NavigationWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  host.add_lang(SRF_NAV_LANG);
  srf_map::viz::add_slam_config(host);  // srf-map 의 플러그인 파일 (InitialPose.ts)
  add_navigation_topics(host);
  add_navigation_rpc(host.rpc(), host.context());
}

SlamWebPlugin::SlamWebPlugin() : VizWebPlugin({"slam", "SLAM", "/srf_nav.js"}) {}

void SlamWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  host.add_lang(SRF_NAV_LANG);
  host.add_topic({"slam_status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"collision_status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"explore_status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
  srf_map::viz::add_slam_config(host);
  WebRpc& rpc = host.rpc();
  srf_engine::Context& context = host.context();
  rpc.add_service("map/slam_mode", [&context](const srf_engine::Json& params) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::Bool>(
        "map_catalog/set_slam_mode", srf_engine::msgs::String{params["mode"].as_string()});
    srf_engine::Json result = srf_engine::Json::object();
    result["ok"] = response.data;
    return result;
  });
  // 혼자 지도 만들기 (FrontierExplorerNode). 어떻게 되는지는 explore_status 로 온다
  const auto explore = std::make_shared<srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>>(context, "explore");
  rpc.add_service("nav/explore", [explore](const srf_engine::Json&) {
    srf_engine::Json result = srf_engine::Json::object();
    result["ok"] = explore->send_goal(srf_engine::msgs::String{R"({"max_seconds":3600})"})->accepted();
    return result;
  });
  rpc.add_action_cancel("nav/explore_cancel", [explore](const srf_engine::Json&) {
    explore->cancel_all_goals();
    return srf_engine::Json::object();
  });
}

MapEditorWebPlugin::MapEditorWebPlugin() : VizWebPlugin({"mapeditor", "srf-nav.common.map_editor", "/srf_nav.js"}) {}

void MapEditorWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  host.add_lang(SRF_NAV_LANG);
  srf_map::viz::add_map_catalog(host);
}

void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids) {
  for (const auto& id : ids) {
    if (id == "slam") {
      registry.add(id, [] { return std::make_unique<SlamWebPlugin>(); });
    } else if (id == "navigation") {
      registry.add(id, [] { return std::make_unique<NavigationWebPlugin>(); });
    } else if (id == "mapeditor") {
      registry.add(id, [] { return std::make_unique<MapEditorWebPlugin>(); });
    }
  }
}

}  // namespace srf_nav::viz
