#pragma once

namespace srf_nav {

// Registers the wire codecs of the nav2 types with the engine's peer network: the navigate_to_pose,
// navigate_through_poses, compute_path_to_pose and compute_path_through_poses actions, the topic speed_limit, and (through srf_map::register_codecs)
// the LoadMap / SaveMap / DeleteMap services. Without them these goals and calls stay local to one process.
// Idempotent and thread-safe. The nodes that serve or call these types (BtNavigatorNode, PlannerServerNode,
// FrontierExplorerNode) and the srf-nav viewer plugins call it themselves; call it too from code
// that only sends these goals or calls to another process (e.g. a remote client with no srf-nav node).
void register_codecs();

}  // namespace srf_nav
