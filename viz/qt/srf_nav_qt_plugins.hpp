#pragma once

#include <memory>
#include <string>
#include <vector>

#include "mapeditor_plugin.hpp"
#include "navigation_plugin.hpp"
#include "slam_plugin.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

namespace srf_nav::viz {

// Adds the Qt viewer panels named in ids — like srf_viz::qt::register_qt_plugins:
//   "slam"       — SLAM start/stop, the SLAM setup in use, collision toggle (saved maps: "maps" of srf-map)
//   "mapeditor"  — map editor tab: paint map.pgm cells, edit map.yaml, start marker, save / save as (map_catalog)
//   "navigation" — Initialpose Estimate, 2D Goal Pose, multi-goal, preview / go / cancel (nav2 actions)
inline void register_qt_plugins(srf_viz::qt::VizPluginRegistry& registry, const std::vector<std::string>& ids) {
  for (const auto& id : ids) {
    if (id == "slam") {
      registry.add(id, [] { return std::make_unique<SlamPlugin>(); });
    } else if (id == "navigation") {
      registry.add(id, [] { return std::make_unique<NavigationPlugin>(); });
    } else if (id == "mapeditor") {
      registry.add(id, [] { return std::make_unique<MapEditorPlugin>(); });
    }
  }
}

}  // namespace srf_nav::viz
