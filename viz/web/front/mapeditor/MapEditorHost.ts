/** 로봇의 출발 위치 (map 좌표) */
export type Start = { x: number; y: number; yaw: number };
export type Done = { ok: boolean; message?: string };

export type MapEditorHost = {
  onTopic(name: 'map_list', callback: (message: SrfViz.Messages[2]) => void): () => void;
  rpc(method: 'map/image', params: { name: string; offset: number; length: number }): Promise<Done & { total: number; pgm: string; yaml?: string; start?: Start }>;
  rpc(method: 'map/image_put', params: { name: string; from: string; offset: number; total: number; yaml: string; start?: Start | null; pgm: string }): Promise<Done>;
  rpc(method: 'map/delete', params: { name: string }): Promise<{ result: boolean; message?: string }>;
} & SrfViz.Host;
