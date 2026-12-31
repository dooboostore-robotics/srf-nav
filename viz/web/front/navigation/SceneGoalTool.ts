import { InitialPose } from 'srf-map';
import { drawnHeight, type GoalDrawing } from './draw/GoalDrawing.ts';
import type { Goal, Goals } from './Goals.ts';
import type { MapGoalTool } from './MapGoalTool.ts';
import type { NavigationHost } from './NavigationHost.ts';

const GRIP_PX = 14;
const HIGHEST = 10;  // m

/**
 * 3D 탭: 미리보기 · 이동 모드에서 누른 곳 = 로봇의 지금 높이 평면 위의 목표. 처음 누른 채 끌면 방향.
 * 찍힌 표식은 (모드가 꺼진 뒤에도) 끌어 옮긴다: Shift + 끌기는 높이만, Ctrl + 끌기는 방향만.
 * 놓아도 보내지 않는다: 맞춘 뒤 [이동] · [경로 미리보기] 를 한 번 더 누르거나 Enter 로 보낸다 (Goals.sendPlaced).
 * 경유점은 2D 탭과 같다 (바닥에 깔린 지도를 보고 찍는다, 높이는 안 쓴다)
 */
export class SceneGoalTool implements SrfViz.Tool3d {
  private flat = false;  // 경유점을 찍는 중
  private plane = 0;  // 끄는 동안 마우스가 있는 평면의 높이: 누른 곳의 것, 표식은 그려진 것
  private before: Goal | null = null;  // 끌기 전의 목표

  constructor(private readonly host: NavigationHost, private readonly goals: Goals, private readonly map: MapGoalTool, private readonly drawing: GoalDrawing) {}

  active() { return !InitialPose.of(this.host).armed && (this.goals.mode !== '' || this.goals.last !== null); }

  down(pointer: SrfViz.Pointer3d, event: PointerEvent) {
    const { goals } = this, { mode, last } = goals;
    if (mode === 'waypoint') {
      const at = pointer.onPlane(0);
      if (!at) return false;
      this.flat = true;
      this.map.down(at);
      return true;
    }
    const mark = last && this.drawing.markOf(last);
    if (last && mark && Math.hypot(mark.x - pointer.x, mark.y - pointer.y) < GRIP_PX) {
      this.plane = drawnHeight(last);
      goals.held = { x: last.x, y: last.y, z: last.z || 0, yaw: last.yaw || 0, preview: last.preview, kind: event.shiftKey ? 'z' : event.ctrlKey ? 'yaw' : 'xy' };
    } else if ((mode === 'preview' || mode === 'move') && !last?.draft) {  // 놓아 둔 목표가 있으면 표식만 잡힌다 (다른 곳은 화면 돌리기)
      const z = this.host.lookup('map', 'base_link')?.z || 0, at = pointer.onPlane(z);
      if (!at) return false;
      this.plane = z;
      goals.held = { x: at.x, y: at.y, z, yaw: 0, preview: mode === 'preview', kind: 'yaw' };
    } else return false;
    this.before = last;
    this.place();
    return true;
  }

  move(pointer: SrfViz.Pointer3d) {
    const { held } = this.goals;
    if (this.flat) {
      const at = pointer.onPlane(0);
      if (at) this.map.move(at);
      return;
    }
    if (!held) return;
    if (held.kind === 'z') {
      const z = pointer.heightAt(held.x, held.y);
      if (z !== null) held.z = Math.max(0, Math.min(HIGHEST, z));
    } else {
      const at = pointer.onPlane(this.plane);
      if (at && held.kind === 'xy') Object.assign(held, { x: at.x, y: at.y });
      else if (at && Math.hypot(at.x - held.x, at.y - held.y) > 0.05) held.yaw = Math.atan2(at.y - held.y, at.x - held.x);
    }
    this.place();
  }

  up() {
    if (this.flat) {
      this.flat = false;
      this.map.up();
    } else this.goals.held = null;
  }

  /** 끌던 목표는 끌기 전으로 */
  cancel() {
    if (this.goals.held) this.goals.last = this.before;
    this.goals.held = null;
    this.flat = false;
    this.map.cancel();
  }

  private place() { this.goals.last = { ...this.goals.held!, draft: true }; }
}
