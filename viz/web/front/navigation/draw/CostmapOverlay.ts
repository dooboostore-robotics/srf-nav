import { t } from 'srf-viz/i18n';
import type { NavigationHost } from '../NavigationHost.ts';
import type { CostmapImages } from './CostmapImages.ts';
import { VoxelDrawing } from './VoxelDrawing.ts';

type Look = { key: 'global_costmap' | 'local_costmap'; order: number; alpha2d: number; alpha3d: number };

/** global · local costmap 표시 하나: 바닥 그림과, 있으면 높이 층 */
export class CostmapOverlay implements SrfViz.Overlay {
  readonly key: Look['key'];
  readonly order: number;
  readonly topics: string[];
  readonly label: SrfViz.Said;
  readonly tool: SrfViz.Said;
  readonly color = 'linear-gradient(90deg, rgb(0,0,255), rgb(255,0,0) 70%, rgb(0,255,255) 70%, rgb(0,255,255) 85%, rgb(255,0,255) 85%)';  // 낮음→높음 · 몸 안 · 벽
  readonly visible = false;
  readonly draw2d: NonNullable<SrfViz.Overlay['draw2d']>;
  readonly draw3d: NonNullable<SrfViz.Overlay['draw3d']>;

  constructor(host: NavigationHost, images: CostmapImages, { key, order, alpha2d, alpha3d }: Look) {
    const topic = `${key}/costmap` as const, voxels = new VoxelDrawing(host, topic);
    this.key = key;
    this.order = order;
    this.topics = [topic, `${topic}_voxels`];
    this.label = this.tool = t(`srf-nav.navigation.${key}`);
    this.draw2d = () => host.draw.grid2d(topic, images.of, alpha2d);
    this.draw3d = (context, info) => { host.draw.grid3d(topic, images.of, alpha3d); voxels.draw(context, info); };
    host.subscribe(`${topic}_voxels`, () => {}, { kind: 21, qos: 'latched' });  // 로봇이 낼 때만 온다 (voxel_layer)
  }
}
