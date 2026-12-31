import type { InitialPoseHost } from 'srf-map';

export type Point = { x: number; y: number };
export type Waypoint = Point & { yaw: number };
export type Path = SrfViz.Messages[9];
export type Costmap = 'global_costmap/costmap' | 'local_costmap/costmap';
export type GoalAction = 'nav/compute_path_to_pose' | 'nav/navigate_to_pose' | 'nav/compute_path_through_poses' | 'nav/navigate_through_poses';
/** <노드>/list_plugins 의 답 */
export type ServerPlugins = { loaded?: { id: string; type: string; description?: string }[]; available?: { type: string }[]; current?: string };

export type NavigationHost = {
  subscribe(name: 'goal_status' | 'slam_status', callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void;
  latest(name: 'plan' | 'local_plan'): Path | undefined;
  latest(name: 'goal_status' | 'slam_status'): SrfViz.Messages[2] | undefined;
  latest(name: `${Costmap}_voxels`): SrfViz.Messages[21] | undefined;
  latest(name: Costmap): SrfViz.Grid | undefined;
  sendGoal(action: GoalAction, goal: object, options: SrfViz.GoalOptions<{ distance_remaining: number }>): Promise<SrfViz.Goal>;
  callService(name: 'nav/list_plugins', request: { node: string }): Promise<ServerPlugins>;
  callService(name: 'nav/set_plugin', request: { node: string; plugin: string }): Promise<{ ok: boolean; error?: string }>;
  getParameters(node: string, names: string[]): Promise<{ values?: Record<string, number> }>;
} & InitialPoseHost;
