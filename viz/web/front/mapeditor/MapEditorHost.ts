/** 로봇의 출발 위치 (map 좌표) */
export type Start = { x: number; y: number; yaw: number };
export type Done = { ok: boolean; message?: string };

export type MapEditorHost = {
  subscribe(name: 'map_list', callback: (message: SrfViz.Messages[2]) => void): () => void;
  callService(name: 'map/image', request: { name: string; offset: number; length: number }): Promise<Done & { total: number; pgm: string; yaml?: string; start?: Start }>;
  callService(name: 'map/image_put', request: { name: string; from: string; offset: number; total: number; yaml: string; start?: Start | null; pgm: string }): Promise<Done>;
  callService(name: 'map/delete', request: { name: string }): Promise<{ result: boolean; message?: string }>;
} & SrfViz.Host;
