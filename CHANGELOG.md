# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Changed

- The texts of the viewer plugins are in `configs/lang/` (were in `artifacts/lang/`). A plugin gives the folder to the viewer (`add_lang` of srf-viz), so they are read at start and not built in.
- **Breaking** for a program that reads the texts: the messages of an action result (`error_msg`) are in English (were Korean), as the log is. They are keys in `artifacts/lang/` now, and the viewers show them in the language of the reader (needs the srf-engine with `i18n::received`).
- Terminal: goals, path previews and the cancel are actions of `srf_viz::core::ActionService` (needs the srf-viz with `core/services/`); `NavActions` is gone. "Cancel / stop" does not wait for a call or a preview before it, and a goal that was not sent yet when it was pressed is dropped. No window blocks the keys while a goal or a path waits for its answer, so it can be stopped then; the next goal or path waits for that answer.
- Web: the height layers of a costmap are read with `cloudReader` of srf-viz (needs the srf-viz that has it).
- Web: the goals are sent as goals of an action (needs the srf-viz with `add_action`). The navigation panel shows how far it is to the goal that was sent from it, why it failed, and that its end is not known when the connection was lost. What the robot is sent is the same.
- Web: `nav/cancel` does not wait for what the page sent before it, and what of that is not done yet is refused (needs the srf-viz with `add_action_cancel` and `add_query_service`).
- The web panels are classes, one file each, in a folder per plugin (`viz/web/front/{slam,navigation,mapeditor}/`), and `index.ts` exports `PluginDefinition`s (needs the srf-viz with them, and the srf-map with `InitialPose` and `SlamConfigReader`). Names of the elements start with `srf-nav-`. The picture of the map editor is an element of its own. The planner, the controller and the SLAM setup are read when their tab opens, and only while it is shown.
- Qt: the plan and the local plan have columns in the table of Apps, as in the web (needs the srf-viz with `AppOverlays::add_column`).
- Qt: the switches of the global and local costmap above the 2D and 3D views come from this plugin, as in the web.
- The web panels are written in TypeScript with SWC (`viz/web/front/*.ts`) and built into one file, `artifacts/viz/web/srf_nav.js`, served as `/srf_nav.js` (was `/plugins/slam.js`, `navigation.js`, `mapeditor.js`). They look and work as before, and need a srf-viz with `srf_viz_web_library` and the srf-map that serves `/srf_map.js`.
- `NavPlannerPlugin` and `NavControllerPlugin` derive from `srf_engine::Plugin`; `PlannerRegistry` and `ControllerRegistry` are `srf_engine::PluginRegistry` of them (needs the srf-engine with `plugin.hpp`). `set_plugin` answers an unknown name in English (`unknown plugin: …`), and `{"ok": false, "error"}` when a plugin fails to load. Removed: `PlannerFactory`, `ControllerFactory`, `nodes/list_plugins.hpp`.
- costmap `voxel_layer`: `max_obstacle_height` limits the 2D grid only. The height layers (`z_voxels`) take every point in their range, so a wheeled App plans in 2D under a table and still has the whole 3D costmap.
- The SLAM / Map panel (web, Qt, terminal) is two panels: **SLAM** here (on/off, state, setup in use, collision monitor) and **Map** in srf-map (id `maps`: load, unload, save, delete, copy, filling when saving). Apps add `"maps"` to their plugins to keep the map buttons. A map copy takes `keyframe_clouds.bin` too.

### Fixed

- Costmap: a beam that did not measure (`NaN`, REP 117: it ends on the robot itself) no longer clears the obstacles behind it. Infinity (nothing there) clears as before.
- frontier_explorer went on to the next frontier when somebody canceled the goal it was driving to, so "Cancel / stop" did not stop the robot for long, and a goal of a person was replaced. Now that ends the exploration. A cancel of the exploration itself is noticed within 0.1 s (was up to `replan_period`).
- Web, Qt: the answer to "Cancel / stop" no longer covers a `goal_status` that came before it ("canceled" was often replaced by "cancel requested").
- Web, 3D view: the mark of a goal is dragged on the plane where it is drawn: one without a height jumped away and turned the wrong way. A drag that is given up puts the goal back, and Enter or "Go" during a drag sends nothing.
- Web: "Cancel / stop" also switches off the initial pose. Before, the next press on the map still moved the App's position.
- Web, Qt: what was chosen (the mode, waypoints, a goal placed in the 3D view) is dropped by "Cancel / stop" and when another App becomes the reference ★. Before, the next press on the map or "Go" sent it, to the other robot too. A double click on "Go" sends the placed goal and does not turn the mode on again. Web: Enter on a focused button presses that button; on "Cancel / stop" it sent the placed goal.
- Qt: goals, "Cancel / stop", the costmap settings and the map editor do not hold up the window either. "Cancel / stop" stops the wheels first, then asks every target at once; a goal that is taken after it is canceled. The map editor is locked while it opens, saves or deletes a map.
- Qt: the lists of planners and controllers and the settings of the costmaps are read and set without holding up the window (was: 5 seconds at a time while the ★ App did not answer, and E-STOP waited with it).
- Cancel clears the drawn path: a canceled `navigate_to_pose` publishes an empty `plan`, and the viewers' cancel button also clears a previewed path.
- Web viewer, SLAM / Map panel: after Start or Stop SLAM the state stayed orange (`slam_mode: mapping`) although it had changed.
- Regulated Pure Pursuit turned to the goal yaw as soon as the end of the path was near, even on the way out of a path that comes back past its end. controller_server (rightly) did not count that as reached, so the robot stood there. Now it turns only when the carrot is the end of the path and closer than `goal_dist_tol`, and only with `use_rotate_to_heading` (as in Nav2). With `use_rotate_to_heading` on (the default), only paths that start or pass within `goal_dist_tol` of their own end and then go farther than the lookahead distance drive differently; other arrivals are as before.
- planner_server: `compute_path_to_pose` and `compute_path_through_poses` run on their own threads and could be inside the same planner plugin at once. Now one at a time, as in Nav2.
- frontier_explorer counted a goal that bt_navigator could not reach (`Succeeded` with an `error_code`) as reached. It is in `failed` now.
- Destroying a node inside a running Context while one of its callbacks was running could touch members already freed: `collision_monitor`, `planner_server`, `bt_navigator` now wait for their callbacks first.
- Theta\* could put path points in blocked cells: a straight segment was checked at sample points or Bresenham cells, not at every cell it touches. Along an exact cell corner the outcome also depended on rounding (arm64). `line_clear` now checks every touched cell with integers; paths can be slightly longer around corners.

### Added

- Web: the SLAM panel makes the map by itself. "Make the map by itself" switches SLAM on and sends an `explore` goal to every target, and stops it again. Only for an App with a `FrontierExplorerNode`, which says what it does on the new topic `explore_status` (latched). Remote peers can send `explore` goals.
- costmap: service `<node>/clear_entirely_<node>` (Nav2) forgets what the sensors marked. Call it after the robot was given a new pose.
- controller_server: `goal_slowdown_dist` (default `0.6`, as before): how near the end it starts to slow down.
- The actions `backup` and `spin` go over the network: another App can tell a robot to back up a little or to turn on the spot.
- The topic `speed_limit` goes over the network: another App can limit the speed of a robot. Before, it stayed inside the App.
- Web: the plugin `navigation` gives `costmapCanvas` to other plugins, so that a costmap has the same colors on their maps.
- Web viewer: buttons above the 2D and 3D view show the global and the local costmap. They are off at first and nothing could switch them on.
- planner_server · controller_server: service `<node>/set_plugin` chooses the planner or controller at run time, also while driving; `list_plugins` tells the `current` one. The Navigation panel (web, Qt) has a list for each.
- Navigation panel (web): the initial pose button is shared with the Map panel of srf-map.
- bt_navigator: `replan_through_poses` (default `false`): `navigate_through_poses` asks planner_server every `replanning_period` whether its path is still free and plans the remaining waypoints again when it is not; without a way through it stops and fails.
- planner_server: service `is_path_valid` (Nav2 IsPathValid, in-process only).
- controller_server: while `failure_tolerance` makes it stand and try again, it logs why once a second.
- collision_monitor: zones whose shape depends on the velocity (Nav2 `type: velocity_polygon`, `velocity_polygons`, `holonomic`), for example to see the rear corners when turning in place. Off unless a zone is given that type.
- controller_server: `failure_tolerance` (Nav2, default `0.0`): while the plugin finds no valid control the robot stands and tries again for this long, then `PATIENCE_EXCEEDED`.
- Costmap: `denoise_layer` (Nav2 DenoiseLayer: `minimal_group_size` 2, `group_connectivity_type` 8) and `<layer>.footprint_clearing_enabled` (default `true`) for `obstacle_layer` and `voxel_layer`: cells under the robot are no longer obstacles.
- SLAM / Map panel (web, Qt, terminal): the SLAM setup the app really runs (nodes, plugins, features, inputs · outputs with Hz), also before SLAM starts (service `planned_nodes`), and how holes are filled when a map is saved.
- planner_server · controller_server: service `<node>/list_plugins` (loaded and available plugins, as JSON).
- SLAM / Map panel: "surface" fills the 2D map from what the camera saw; a map copy takes `splats.ply` too and is one call (`map/copy`), and a save says what is missing.
- Costmap: `cloud_min_range` (default 0) drops cloud points right in front of the sensor, such as the robot's own gripper. controller_server remembers that the position was reached while it turns to the goal yaw.
- Regulated Pure Pursuit: `allow_reversing` (Nav2, default `false`).
- docs: [architecture](docs/architecture.md) and [messages](docs/messages.md) (fields and error codes, compared with Nav2).
- Terminal viewer: the goal is a robot moving along a line with the metres left on the plan (`NavigationModel::trip`); the SLAM page shows keyframes and loop closures.

### Changed

- The texts of the viewer plugins are in `artifacts/lang/`, one file per language, and shown in the language of the viewer (see "Texts in other languages" of srf-engine).
- Every topic can be switched off and on while the node runs with a bool parameter (`enable_cmd_vel`, `enable_plan`, `enable_costmap`, …). It replaces the service `<costmap_name>/set_publish`. A switched-off velocity topic sends one zero first.
- The web viewer's map import takes the robot as `name#id` (srf-viz tags).
- `goal_status` names the new `GoalStatus::Unknown` (link to the server lost) `unknown`.
- `cmd_vel` from the controller server, velocity smoother and collision monitor uses `QOS_CMD_VEL` (dropped once older than 0.3 s).
- `BtNavigatorNode` and `FrontierExplorerNode` create all their actions from the node, so name remapping (`Context::Options::remappings`) covers them and they show up in the node's diagnostics.
- SLAM / Map panel (web, Qt, TUI) and map editor read `map_list` as srf-map's JSON array `[{name, origin, id}]`; the `map_ids` topic is gone (no longer relayed). The TUI map list shows `name · origin/id` too.
- The map nodes moved to [srf-map](https://github.com/dooboostore-robotics/srf-map): `srf_nav::MapServerNode` · `MapSaverNode` · `MapCatalogNode` → `srf_map::…` (`srf_map/nodes/map_*_node.hpp`), `srf_nav/map_srv.hpp` → `srf_map/map_srv.hpp` (`srf_map::LoadMapRequest`, …), their codecs → `srf_map::register_codecs()` (still called by `srf_nav::register_codecs()`). Node names, services, wire names and parameters are unchanged. The costmap stays here.
- Node classes and their files end in `Node`: `BtNavigator`, `Navigator`, `PlannerServer`, `ControllerServer`, `BehaviorServer`, `VelocitySmoother`, `CollisionMonitor`, `MapServer`, `MapSaver`, `MapCatalog`, `FrontierExplorer` → `…Node` (`nodes/map_server.hpp` → `nodes/map_server_node.hpp`, …); `nodes/costmap.hpp` → `nodes/costmap_node.hpp`. Node names, topics, services and parameters are unchanged.
- Web `navigation` plugin now draws the costmaps, plan, local plan, goal and waypoints and handles goal / 2D Pose / waypoint map clicks (moved from the srf-viz core); the web plugins relay the nav and map topics they read.

### Added

- 3D navigation for robots with altitude (drones), all opt-in — ground robots behave exactly as before by default:
  costmap `voxel_layer` (PointCloud2 sources such as `map_surface`, `min_obstacle_height` / `max_obstacle_height` band projected to 2D, `z_voxels` / `z_resolution` / `origin_z` height layers in `Costmap::voxels`; each message replaces that source's obstacles);
  Navfn · Smac 2D · Theta\* search the height layers in 3D (`create_plan_3d`), other planners get a start → goal altitude ramp; planner server keeps start / goal `z` (`keep_altitude`: a 2D goal is flown at the robot's current height);
  controllers check collisions at their own altitude; controller server follows path `z` with `linear.z` (`max_vel_z`, `altitude_gain`, `altitude_lookahead_dist`, `general_goal_checker.z_goal_tolerance`);
  holonomic `linear.y` in DWB (`min_vel_y` / `max_vel_y` / `acc_lim_y` / `decel_lim_y` / `vy_samples`) and MPPI (`motion_model: Omni`, `vy_std`, `vy_max`);
  velocity smoother passes `linear.y` / `linear.z` (`max_linear_speed_y|z`, `max_linear_accel_y|z`); collision monitor checks strafes in their direction and passes `linear.z`.
- Navigation split out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) as its own repository (`srf_nav`, CMake target `srf::nav`), with its history. Header paths are unchanged (`srf/nav/...`, `srf/nav/navigator.hpp`, `srf/nav/velocity_smoother.hpp`, `srf/nav/collision_monitor.hpp`).
- Nav2-style stack: `BtNavigator`, `PlannerServer`, `ControllerServer`, `BehaviorServer`, `CostmapNode` (static, obstacle, inflation layers; keepout and speed filters).
- Global planner plugins (Navfn, Theta\*, Smac 2D, Smac Hybrid) and local controller plugins (Regulated Pure Pursuit, DWB, MPPI, Rotation Shim).
- Standalone driving nodes: `Navigator` (A\* + path following), `VelocitySmoother`, `CollisionMonitor`.
- Tests (`srf_nav_tests`): the stack end to end and its plugins, the costmap filters, and a concurrency stress test.
- Benchmark `srf_nav2_bench`.
- The nav2 messages, moved from srf-engine: `srf/nav/msgs.hpp` (actions, `SpeedLimit`) and `srf/nav/map_srv.hpp` (LoadMap / SaveMap / DeleteMap).
- `srf::nav::register_codecs()` (`srf/nav/codecs.hpp`): the wire codecs of the navigate / compute-path actions and the map services, moved from srf-engine with the same names and byte layout (a test pins the bytes). The nodes that use them and the viewer plugins register them on construction.
- Map nodes moved from srf-engine: `MapServer`, `MapSaver`, `MapCatalog`; and frontier exploration: `FrontierExplorer` (`explore` action). With their tests (`test_map_nodes`, `test_map_catalog_markers`, `test_explore`) and docs.
- Viewer plugins under `viz/` (moved from srf-viz): Qt `srf::nav_viz_qt` (`slam`, `navigation` docks) and web `srf::nav_viz_web` (`slam`, `navigation`, `mapeditor` panels with the `nav/*` and `map/*` gateway RPCs, same names as before).

### Changed

- Headers, namespace and CMake target renamed to `srf_nav`: `srf_nav/...`, `srf_nav::` (sub-namespaces such as `srf_nav::costmap` stay below it) and `srf_nav::srf_nav`; viewer plugins `srf_nav::viz_qt` and `srf_nav::viz_web` (were `srf/nav/`, `srf::nav`, `srf::nav_viz_qt`, `srf::nav_viz_web`). Engine types are `srf_engine::` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.
- One-step build: srf-engine is fetched from GitHub when it is not next to the repo (`SRF_ENGINE_GIT_TAG`, default `main`); README quick start in one command line.
- Flat public layout: the path is the library is the namespace. Headers moved from `srf/nodes/nav2/…` and `srf/nodes/{navigator,velocity_smoother,collision_monitor}.hpp` to `srf/nav/…` (`costmap/`, `planners/`, `controllers/` kept as sub-folders), sources from `src/nodes/…` to `src/…`; the messages are `srf/nav/msgs.hpp` and `srf/nav/map_srv.hpp` (were `srf/msgs/nav2_msgs.hpp`, `nav2_srv.hpp` in the engine), the map nodes `srf/nav/map_*.hpp`, the explorer `srf/nav/explore/frontier_explorer.hpp`.
- Namespaces `srf::nodes::nav2`, `srf::nodes` (for these nodes) and `srf::msgs::nav2` became `srf::nav`. Class, message, action, service and topic names are unchanged (they mirror Nav2), and so is the wire format.
