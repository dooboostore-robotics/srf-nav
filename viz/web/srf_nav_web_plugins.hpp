#pragma once

#include <string>
#include <vector>

#include "srf_viz/web/viz_web_plugins.hpp"

namespace srf_nav::viz {

// Web viewer panels for srf-nav. Each plugin's configure() adds this repo's viz/web/www (the browser modules) to the
// gateway's static folders, registers the nav2 wire codecs and attaches the gateway RPCs its panel calls:
//   navigation — /plugins/navigation.js: the panel, the map displays global/local costmap · plan · local plan · goal ·
//                waypoints and the map tool (click/drag = goal, Initialpose Estimate, waypoints); relays the costmaps, plan,
//                local_plan, goal_status, slam_status; nav/navigate_to_pose, nav/compute_path_to_pose, nav/navigate_through_poses,
//                nav/compute_path_through_poses, nav/cancel (the nav2 actions of bt_navigator / planner_server)
//   slam       — /plugins/slam.js; relays map, map_list, map_name, map_status, slam_status, collision_status; map/load, map/save, map/delete, map/unload, map/slam_mode, map/image,
//                map/image_put (the map_catalog services), slam/config (the SLAM setup running in the app, core/slam_config.hpp)
//   mapeditor  — /plugins/mapeditor.js; the same map/* RPCs
// The core viewer (srf-viz www/app.js) also calls nav/* for click-to-go and cancel; with "navigation" registered
// those work too.
class NavigationWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  NavigationWebPlugin();
  void configure(srf_viz::web::VizWebHost& host) override;
};

class SlamWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  SlamWebPlugin();
  void configure(srf_viz::web::VizWebHost& host) override;
};

class MapEditorWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  MapEditorWebPlugin();
  void configure(srf_viz::web::VizWebHost& host) override;
};

// Adds the plugins named in ids ("slam", "navigation", "mapeditor"), in that order — like
// srf_viz::web::register_web_plugins.
void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids);

}  // namespace srf_nav::viz
