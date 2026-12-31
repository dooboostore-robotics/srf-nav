import type { Costmap, NavigationHost } from '../NavigationHost.ts';
import { Voxels } from './Voxels.ts';

/**
 * 높이 층 costmap 을 3D 탭에 부피로. 받은 장마다 한 번 푼다.
 * WebGL (info.drawPoints) 이 없으면 CPU 로: 점마다 투영해 같은 색끼리 한 번에 칠한다 (느리고 껍질 · 안개 없이 색 점)
 * shortcut: 높이 자르기 · 투명도 조절은 없다 (플러그인에 슬라이더를 다는 길이 없다) — 속이 안 보여 답답하면 코어에 설정 칸을 낸다
 */
export class VoxelDrawing {
  private readonly made = new WeakMap<SrfViz.Messages[21], Voxels | null>();

  constructor(private readonly host: NavigationHost, private readonly costmap: Costmap) {}

  draw(context: CanvasRenderingContext2D, info: SrfViz.View3d) {
    const name = `${this.costmap}_voxels` as const, cloud = this.host.latest(name), resolution = this.host.latest(this.costmap)?.resolution;  // 바닥 칸 크기 — 같이 오는 2D costmap 에서
    if (!cloud?.fields || !resolution) return;
    if (!this.made.has(cloud)) this.made.set(cloud, Voxels.of(cloud, resolution));
    const voxels = this.made.get(cloud), frame = this.host.frameTransform(cloud.header.frame);
    if (!voxels || !frame) return;
    const { xyz, color, count, solid } = voxels, cell = Math.max(voxels.cell, resolution);
    const px = Math.min(info.width, info.height) * 0.95 * cell;  // 깊이 1 에서 칸 한 변의 화면 크기 (코어의 투영과 같다)
    if (!info.drawPoints({ key: name, xyz, color, channels: 4, count, solid, frame, size: [px * 1.6, 2, 160] })) this.dots(context, info, voxels, frame);
  }

  private dots(context: CanvasRenderingContext2D, { project3d }: SrfViz.View3d, { xyz, color, count }: Voxels, frame: { x: number; y: number; yaw: number }) {
    const c = Math.cos(frame.yaw), s = Math.sin(frame.yaw), paths = new Map<number, Path2D>();
    for (let i = 0; i < count; ++i) {
      const at = project3d(frame.x + c * xyz[i * 3] - s * xyz[i * 3 + 1], frame.y + s * xyz[i * 3] + c * xyz[i * 3 + 1], xyz[i * 3 + 2]);
      if (!at) continue;
      const key = ((color[i * 4] >> 4) << 8) | ((color[i * 4 + 1] >> 4) << 4) | (color[i * 4 + 2] >> 4);
      let path = paths.get(key);
      if (!path) paths.set(key, (path = new Path2D()));
      path.rect(at.x - 1.5, at.y - 1.5, 3, 3);
    }
    for (const [key, path] of paths) {
      context.fillStyle = '#' + key.toString(16).padStart(3, '0');
      context.fill(path);
    }
  }
}
