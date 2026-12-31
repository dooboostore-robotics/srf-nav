import type { NavigationHost, Point } from '../NavigationHost.ts';

type Look = { topic: 'plan' | 'local_plan'; color: string; width: number; marks?: boolean };
const ARROW_EVERY = 40;  // px

/** plan · local_plan. marks: 2D 에서 시작 = 초록 점, 목적지 = 빨간 고리, 길을 따라 진행 방향 화살표 */
export class PathDrawing {
  constructor(private readonly host: NavigationHost, private readonly look: Look) {}

  draw2d(context: CanvasRenderingContext2D, { worldToScreen }: SrfViz.View2d) {
    const screens = this.points().map(({ x, y }) => worldToScreen(x, y));
    if (!screens.length) return;
    this.line(context, screens);
    if (this.look.marks) this.mark(context, screens);
  }

  /** 그 높이에 (pose z: 드론) */
  draw3d(context: CanvasRenderingContext2D, { project3d }: SrfViz.View3d) {
    const points = this.points();
    if (points.length) this.line(context, points.map(({ x, y, z }) => project3d(x, y, z)));
  }

  private points() {
    const path = this.host.latest(this.look.topic), at = path?.poses.length ? this.host.frameTransform(path.header.frame) : null;
    return at ? path!.poses.map(({ pose: { position } }) => ({ ...this.host.transformPoint(at, position.x, position.y), z: (at.z || 0) + (position.z || 0) })) : [];
  }

  /** null = 화면 뒤: 거기서 끊는다 */
  private line(context: CanvasRenderingContext2D, screens: (Point | null)[]) {
    context.beginPath();
    screens.forEach((screen, i) => { if (screen) screens[i - 1] ? context.lineTo(screen.x, screen.y) : context.moveTo(screen.x, screen.y); });
    context.strokeStyle = this.look.color;
    context.lineWidth = this.look.width;
    context.stroke();
  }

  private mark(context: CanvasRenderingContext2D, screens: Point[]) {
    context.fillStyle = this.look.color;
    let travelled = 0;
    for (let i = 1; i < screens.length; ++i) {
      const { x, y } = screens[i], dx = x - screens[i - 1].x, dy = y - screens[i - 1].y, step = Math.hypot(dx, dy);
      travelled += step;
      if (travelled < ARROW_EVERY || step < 0.5) continue;
      travelled = 0;
      const angle = Math.atan2(dy, dx), corner = (turn: number, size: number) => [x + size * Math.cos(angle + turn), y + size * Math.sin(angle + turn)] as const;
      context.beginPath();
      context.moveTo(...corner(0, 7));
      context.lineTo(...corner(2.5, 6));
      context.lineTo(...corner(-2.5, 6));
      context.closePath();
      context.fill();
    }
    const first = screens[0], last = screens[screens.length - 1];
    context.fillStyle = '#2ecc71';
    context.beginPath();
    context.arc(first.x, first.y, 5, 0, Math.PI * 2);
    context.fill();
    context.strokeStyle = '#ff3b30';
    context.lineWidth = 2.5;
    context.beginPath();
    context.arc(last.x, last.y, 7, 0, Math.PI * 2);
    context.stroke();
  }
}
