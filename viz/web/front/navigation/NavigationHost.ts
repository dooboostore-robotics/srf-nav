import type { initialPoseButton } from 'srf-map';

export type Point = { x: number; y: number };
export type Waypoint = Point & { yaw: number };
export type Path = SrfViz.Messages[9];
export type Costmap = 'global_costmap/costmap' | 'local_costmap/costmap';
type Accepted = { accepted: boolean; error?: string };
/** <노드>/list_plugins 의 답 */
export type ServerPlugins = { loaded?: { id: string; type: string; description?: string }[]; available?: { type: string }[]; current?: string };

export type NavigationHost = {
  onTopic(name: 'goal_status' | 'slam_status', callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void;
  latest(name: 'plan' | 'local_plan'): Path | undefined;
  latest(name: 'goal_status' | 'slam_status'): SrfViz.Messages[2] | undefined;
  latest(name: `${Costmap}_voxels`): SrfViz.Messages[21] | undefined;
  latest(name: Costmap): SrfViz.Grid | undefined;
  rpc(method: 'nav/compute_path_to_pose' | 'nav/navigate_to_pose', params: Waypoint & { z?: number }): Promise<Accepted>;
  rpc(method: 'nav/compute_path_through_poses' | 'nav/navigate_through_poses', params: { poses: Waypoint[] }): Promise<Accepted>;
  rpc(method: 'nav/list_plugins', params: { node: string }): Promise<ServerPlugins>;
  rpc(method: 'nav/set_plugin', params: { node: string; plugin: string }): Promise<{ ok: boolean; error?: string }>;
  getParameters(node: string, names: string[]): Promise<{ values?: Record<string, number> }>;
} & Parameters<typeof initialPoseButton>[0];
