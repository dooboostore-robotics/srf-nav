import type { Goals } from './Goals.ts';
import type { Point } from './NavigationHost.ts';

/** 2D 지도 누르기: 누른 곳 = 자리, 끌면 방향 */
export class MapGoalTool implements SrfViz.MapTool {
  constructor(private readonly goals: Goals) {}

  active() { return this.goals.mode !== ''; }
  down({ x, y }: Point) { this.goals.pressed = { x, y, cx: x, cy: y }; }
  move({ x, y }: Point) { if (this.goals.pressed) Object.assign(this.goals.pressed, { cx: x, cy: y }); }
  up() { this.goals.release(); }
  cancel() { this.goals.pressed = null; }
}
