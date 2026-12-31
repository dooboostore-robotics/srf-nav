import { tr } from 'srf-viz/i18n';
import type { Goal, Goals } from '../Goals.ts';
import type { NavigationHost, Point } from '../NavigationHost.ts';
import { arrowHead } from './arrow_head.ts';

const FLOOR = 0.05;  // m, 3D 에서 바닥에 놓는 것
const ORANGE = '#ffb36b', GREEN = '#54d18c';

/** 3D 에서 표식이 그려지는 높이: 높이 없는 목표는 0.5 m 에 보인다 */
export const drawnHeight = ({ z }: Goal) => z || 0.5;

/** 보낸 · 놓아 둔 목표와 경유점 */
export class GoalDrawing {
  private project?: SrfViz.View3d['project3d'];  // 마지막으로 그린 3D 화면의 것

  constructor(private readonly host: NavigationHost, private readonly goals: Goals) {}

  /** 3D 화면에서 그 목표의 표식이 있는 자리 */
  markOf(goal: Goal) { return this.project?.(goal.x, goal.y, drawnHeight(goal)) ?? null; }

  draw2d(context: CanvasRenderingContext2D, info: SrfViz.View2d) {
    this.goal2d(context, info);
    this.waypoints2d(context, info);
  }

  private goal2d(context: CanvasRenderingContext2D, { worldToScreen }: SrfViz.View2d) {
    const goal = this.goals.last, at = goal && this.host.frameTransform('map');
    if (!goal || !at) return;
    const point = this.host.transformPoint(at, goal.x, goal.y), screen = worldToScreen(point.x, point.y);
    context.strokeStyle = goal.preview ? ORANGE : GREEN;
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(screen.x - 7, screen.y); context.lineTo(screen.x + 7, screen.y);
    context.moveTo(screen.x, screen.y - 7); context.lineTo(screen.x, screen.y + 7);
    context.stroke();
    // 도착 방향: 22 px 화살표 (지도를 돌려 봐도 맞게 화면의 두 점으로 잰다)
    const yaw = at.yaw + (goal.yaw || 0), far = worldToScreen(point.x + Math.cos(yaw), point.y + Math.sin(yaw));
    const angle = Math.atan2(far.y - screen.y, far.x - screen.x), tip = { x: screen.x + 22 * Math.cos(angle), y: screen.y + 22 * Math.sin(angle) };
    context.fillStyle = context.strokeStyle;
    context.beginPath();
    context.moveTo(screen.x, screen.y); context.lineTo(tip.x, tip.y);
    context.stroke();
    arrowHead(context, tip, angle, 8);
  }

  private waypoints2d(context: CanvasRenderingContext2D, { worldToScreen, view }: SrfViz.View2d) {
    const { waypoints, pressed } = this.goals;
    if (!waypoints.length && !pressed) return;
    const arrow = (screen: Point, yaw: number, color: string) => {
      const length = Math.max(0.45 * view.scale, 18), tip = { x: screen.x + Math.cos(yaw) * length, y: screen.y - Math.sin(yaw) * length };
      context.strokeStyle = context.fillStyle = color;
      context.lineWidth = 2;
      context.beginPath();
      context.moveTo(screen.x, screen.y);
      context.lineTo(tip.x, tip.y);
      context.stroke();
      arrowHead(context, tip, Math.atan2(tip.y - screen.y, tip.x - screen.x), 8);
    };
    const screens = waypoints.map(({ x, y }) => worldToScreen(x, y));
    context.strokeStyle = 'rgba(255, 179, 107, 0.9)';
    context.lineWidth = 1.5;
    context.setLineDash([5, 4]);
    context.beginPath();
    screens.forEach(({ x, y }, i) => (i ? context.lineTo(x, y) : context.moveTo(x, y)));
    context.stroke();
    context.setLineDash([]);
    context.font = '11px system-ui';
    screens.forEach((screen, i) => {
      arrow(screen, waypoints[i].yaw || 0, 'rgba(255, 179, 107, 0.95)');
      context.fillStyle = i === screens.length - 1 ? ORANGE : 'rgba(255, 179, 107, 0.75)';
      context.beginPath();
      context.arc(screen.x, screen.y, 7, 0, Math.PI * 2);
      context.fill();
      context.fillStyle = '#1b2230';
      context.fillText(String(i + 1), screen.x - (i + 1 >= 10 ? 6 : 3), screen.y + 4);
    });
    if (!pressed) return;
    const start = worldToScreen(pressed.x, pressed.y), dx = pressed.cx - pressed.x, dy = pressed.cy - pressed.y;
    arrow(start, dx * dx + dy * dy > 1e-4 ? Math.atan2(dy, dx) : 0, 'rgba(120, 200, 255, 0.95)');
    context.strokeStyle = 'rgba(120, 200, 255, 0.9)';
    context.lineWidth = 1.5;
    context.beginPath();
    context.arc(start.x, start.y, 7, 0, Math.PI * 2);
    context.stroke();
  }

  waypoints3d(context: CanvasRenderingContext2D, { project3d }: SrfViz.View3d) {
    this.project = project3d;
    const { waypoints, pressed } = this.goals;
    const from = pressed && project3d(pressed.x, pressed.y, FLOOR), to = pressed && project3d(pressed.cx, pressed.cy, FLOOR);
    if (from && to) {  // 끄는 중: 누른 곳 → 끄는 곳
      context.strokeStyle = context.fillStyle = ORANGE;
      context.lineWidth = 2;
      context.beginPath();
      context.moveTo(from.x, from.y);
      context.lineTo(to.x, to.y);
      context.stroke();
      if (Math.hypot(to.x - from.x, to.y - from.y) > 6) arrowHead(context, to, Math.atan2(to.y - from.y, to.x - from.x), 10, 0.4);
      context.beginPath();
      context.arc(from.x, from.y, 5, 0, Math.PI * 2);
      context.fill();
    }
    if (waypoints.length) context.font = '11px system-ui';
    waypoints.forEach(({ x, y, yaw }, i) => {
      const point = project3d(x, y, FLOOR);
      if (!point) return;
      const tip = project3d(x + Math.cos(yaw || 0) * 0.45, y + Math.sin(yaw || 0) * 0.45, FLOOR);
      if (tip) {
        context.strokeStyle = 'rgba(255, 179, 107, 0.9)';
        context.lineWidth = 1.5;
        context.beginPath();
        context.moveTo(point.x, point.y);
        context.lineTo(tip.x, tip.y);
        context.stroke();
      }
      context.fillStyle = 'rgba(255, 179, 107, 0.9)';
      context.beginPath();
      context.arc(point.x, point.y, i === waypoints.length - 1 ? 5 : 3.5, 0, Math.PI * 2);
      context.fill();
      context.fillStyle = '#1b2230';
      context.fillText(String(i + 1), point.x - 3, point.y + 4);
    });
  }

  /** 그 높이에 점과 0.6 m 화살표, 바닥까지 기둥. 아직 안 보낸 목표는 주황 */
  goal3d(context: CanvasRenderingContext2D, { project3d }: SrfViz.View3d) {
    this.project = project3d;
    const goal = this.goals.last, at = goal && this.host.frameTransform('map');
    if (!goal || !at) return;
    const { x, y } = this.host.transformPoint(at, goal.x, goal.y), z = drawnHeight(goal), bottom = project3d(x, y, 0), top = project3d(x, y, z);
    if (!bottom || !top) return;
    if (goal.z || goal.draft) {
      context.fillStyle = '#c9d4e3';
      context.font = '11px system-ui';
      context.fillText(`${(goal.z || 0).toFixed(2)} m${goal.draft ? ` · ${tr('srf-nav.navigation.go_sends_it')}` : ''}`, top.x + 8, top.y + 4);
    }
    context.strokeStyle = context.fillStyle = goal.draft ? ORANGE : GREEN;
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(bottom.x, bottom.y);
    context.lineTo(top.x, top.y);
    context.stroke();
    context.beginPath();
    context.arc(top.x, top.y, goal.draft ? 6 : 4, 0, Math.PI * 2);
    context.fill();
    const yaw = at.yaw + (goal.yaw || 0), tip = project3d(x + Math.cos(yaw) * 0.6, y + Math.sin(yaw) * 0.6, z);
    if (!tip) return;
    context.beginPath();
    context.moveTo(top.x, top.y);
    context.lineTo(tip.x, tip.y);
    context.stroke();
    arrowHead(context, tip, Math.atan2(tip.y - top.y, tip.x - top.x), 9);
  }
}
