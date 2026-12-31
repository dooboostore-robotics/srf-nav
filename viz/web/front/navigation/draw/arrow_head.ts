import type { Point } from '../NavigationHost.ts';

/** 화살촉: tip 에서 뒤로 size 픽셀, 지금의 fillStyle 로 */
export function arrowHead(context: CanvasRenderingContext2D, tip: Point, angle: number, size: number, spread = 0.45) {
  context.beginPath();
  context.moveTo(tip.x, tip.y);
  context.lineTo(tip.x - size * Math.cos(angle - spread), tip.y - size * Math.sin(angle - spread));
  context.lineTo(tip.x - size * Math.cos(angle + spread), tip.y - size * Math.sin(angle + spread));
  context.closePath();
  context.fill();
}
