#include "srf_nav_web_plugins.hpp"

#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/map_copy.hpp"
#include "core/slam_config.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_map/map_srv.hpp"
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

// nav/*: the nav2 actions (moved from srf-viz's core RPCs; same names and parameters).
void add_navigation_rpc(WebRpc& rpc, srf_engine::Context& context) {
  auto nav = std::make_shared<NavState>(context);

  rpc.add("nav/navigate_to_pose", [nav, &context](const srf_engine::Json& params, const WebRpc::Notify&) {
    const std::string frame = params["frame"].as_string("map");
    const auto pose = pose_from_json(params, context.now(), frame);
    const auto goal = nav->navigate->send_goal(NavigateToPoseGoal{pose, ""});  // 가던 목표 (경유점 포함) 는 bt_navigator 가 새것으로 바꾼다
    srf_engine::Json result = srf_engine::Json::object();
    result["accepted"] = goal->accepted();
    if (goal->accepted()) result["goal_id"] = goal->goal_id();
    return result;
  });

  rpc.add("nav/compute_path_to_pose", [nav, &context](const srf_engine::Json& params,
                                                      const WebRpc::Notify&) {
    const std::string frame = params["frame"].as_string("map");
    const auto pose = pose_from_json(params, context.now(), frame);
    const auto handle = nav->path->send_goal(
        ComputePathToPoseGoal{pose, {}, "", false});
    srf_engine::Json result = srf_engine::Json::object();
    result["accepted"] = handle->accepted();
    return result;
  });

  rpc.add("nav/navigate_through_poses", [nav, &context](const srf_engine::Json& params,
                                                        const WebRpc::Notify&) {
    const std::string frame = params["frame"].as_string("map");
    const auto poses = poses_from_json(params, context.now(), frame);
    srf_engine::Json result = srf_engine::Json::object();
    if (poses.empty()) {
      result["accepted"] = false;
      result["error"] = srf_viz::tr("No waypoints");
      return result;
    }
    const auto goal = nav->through->send_goal(NavigateThroughPosesGoal{poses, ""});
    result["accepted"] = goal->accepted();
    if (goal->accepted()) result["goal_id"] = goal->goal_id();
    return result;
  });

  rpc.add("nav/compute_path_through_poses", [nav, &context](const srf_engine::Json& params,
                                                            const WebRpc::Notify&) {
    const std::string frame = params["frame"].as_string("map");
    const auto poses = poses_from_json(params, context.now(), frame);
    srf_engine::Json result = srf_engine::Json::object();
    if (poses.empty()) {
      result["accepted"] = false;
      result["error"] = srf_viz::tr("No waypoints");
      return result;
    }
    const auto handle = nav->path_through->send_goal(
        ComputePathThroughPosesGoal{poses, {}, "", false});
    result["accepted"] = handle->accepted();
    return result;
  });

  // 요청의 app (대상 로봇) 의 이동 목표를 모두 — 누가 보냈든 정지 버튼이면 선다
  rpc.add("nav/cancel", [nav](const srf_engine::Json&, const WebRpc::Notify&) {
    const bool single = nav->navigate->cancel_all_goals();
    const bool canceled = nav->through->cancel_all_goals() || single;
    srf_engine::Json result = srf_engine::Json::object();
    result["ok"] = true;
    result["canceled"] = canceled;
    return result;
  });
}

// map/*: the map_catalog services (moved from srf-viz's core RPCs; same names and parameters).
void add_map_rpc(WebRpc& rpc, srf_engine::Context& context) {
  rpc.add("map/load", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    const std::string name = params["name"].as_string();
    const auto response = context.services().call<srf_map::LoadMapRequest,
                                                  srf_map::LoadMapResponse>(
        "map_catalog/load_map", srf_map::LoadMapRequest{name});
    srf_engine::Json result = srf_engine::Json::object();
    result["result"] = response.result;
    return result;
  });

  rpc.add("map/save", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    srf_map::SaveMapRequest request;
    request.map_url = params["name"].as_string();
    const auto response = context.services().call<srf_map::SaveMapRequest,
                                                  srf_map::SaveMapResponse>(
        "map_catalog/save_map", request);
    srf_engine::Json result = srf_engine::Json::object();
    result["result"] = response.result;
    result["message"] = response.message;
    return result;
  });

  // 지도 편집기: map.pgm 을 base64 로 주고받는다 (파일은 로봇 쪽 map_catalog 가 가진다)
  for (const char* method : {"map/image", "map/image_put"}) {
    const std::string service = std::string("map_catalog/") + (std::string(method) == "map/image" ? "get_map_image" : "put_map_image");
    rpc.add(method, [&context, service](const srf_engine::Json& params, const WebRpc::Notify&) -> srf_engine::Json {
      try {
        const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(service, srf_engine::msgs::String{params.dump()});
        return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
      } catch (const std::exception& error) {
        srf_engine::Json result = srf_engine::Json::object();
        result["ok"] = false;
        result["message"] = error.what();
        return result;
      }
    });
  }

  // planner_server · controller_server 의 플러그인 목록 ({node}): 그 노드의 list_plugins 서비스 JSON 그대로
  rpc.add("nav/list_plugins", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(
        params["node"].as_string() + "/list_plugins", srf_engine::msgs::String{});
    return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
  });

  // 다른 로봇의 지도를 보는 로봇 (이 요청의 app) 으로 복사한다: {from: "이름#id" 꼬리표, name, as}. 큰 지도는 오래 걸려 다른 명령을 막지 않게 따로 돈다
  rpc.add("map/copy", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    srf_engine::Json result = srf_engine::Json::object();
    try {
      const std::string as = params["as"].as_string();
      copy_map_files(context, srf_engine::net::parse_app(params["from"].as_string()), srf_engine::net::detail::publish_target(), params["name"].as_string(), as);
      result["ok"] = true;
      result["name"] = as;
    } catch (const std::exception& error) {
      result["ok"] = false;
      result["message"] = error.what();
    }
    return result;
  }, true);

  rpc.add("map/delete", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    const auto response = context.services().call<srf_map::DeleteMapRequest,
                                                  srf_map::DeleteMapResponse>(
        "map_catalog/delete_map",
        srf_map::DeleteMapRequest{params["name"].as_string()});
    srf_engine::Json result = srf_engine::Json::object();
    result["result"] = response.result;
    result["message"] = response.message;
    return result;
  });

  rpc.add("map/unload", [&context](const srf_engine::Json&, const WebRpc::Notify&) {
    (void)context.services().call<srf_engine::msgs::Empty, srf_engine::msgs::Empty>("map_catalog/unload_map",
                                                            srf_engine::msgs::Empty{});
    return srf_engine::Json::object();
  });

  rpc.add("map/slam_mode", [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::Bool>(
        "map_catalog/set_slam_mode", srf_engine::msgs::String{params["mode"].as_string()});
    srf_engine::Json result = srf_engine::Json::object();
    result["ok"] = response.data;
    return result;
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

void add_map_topics(srf_viz::web::VizWebHost& host) {
  using srf_engine::net::Kind;
  host.add_topic({"map", Kind::Grid, srf_engine::QOS_LATCHED});
  host.add_topic({"map_list", Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"map_name", Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"map_status", Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"slam_status", Kind::String, srf_engine::QOS_LATCHED});
  host.add_topic({"collision_status", Kind::String, srf_engine::QOS_LATCHED});
}

}  // namespace

NavigationWebPlugin::NavigationWebPlugin() : VizWebPlugin({"navigation", srf_viz::i18n::tr_later("Navigation"), "/plugins/navigation.js"}) {}

void NavigationWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  add_navigation_topics(host);
  add_navigation_rpc(host.rpc(), host.context());
}

SlamWebPlugin::SlamWebPlugin() : VizWebPlugin({"slam", srf_viz::i18n::tr_later("SLAM / Map"), "/plugins/slam.js"}) {}

void SlamWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  add_map_topics(host);
  add_map_rpc(host.rpc(), host.context());
  // 적용된 SLAM 구성 ({app: "이름#id", fresh}) — core/slam_config.hpp
  host.rpc().add("slam/config", [reader = std::make_shared<SlamConfigReader>(host.context())](const srf_engine::Json& params, const WebRpc::Notify&) {
    return reader->read(params["app"].as_string(), params["fresh"].as_bool()).json();
  });
}

MapEditorWebPlugin::MapEditorWebPlugin() : VizWebPlugin({"mapeditor", srf_viz::i18n::tr_later("Map editor"), "/plugins/mapeditor.js"}) {}

void MapEditorWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_NAV_VIZ_WEB_WWW);
  add_map_topics(host);
  add_map_rpc(host.rpc(), host.context());  // same handlers as "slam"; adding them twice just replaces them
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
