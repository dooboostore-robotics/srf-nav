import type { Start } from './MapEditorHost.ts';
import type { Pgm } from './Pgm.ts';

const UNDO_LIMIT = 30;

/** 열어서 고치는 지도 하나 */
export class EditedMap {
  startChanged = false;
  private readonly before: Uint8Array[] = [];

  /** yaml: map.yaml 의 글 · start: 로봇의 출발 위치 */
  constructor(public name: string, readonly pgm: Pgm, public yaml: string, public start: Start | null) {}

  /** 지금부터의 한 획이 되돌리기 한 단계다 */
  keep() {
    this.before.push(this.pgm.data.slice());
    if (this.before.length > UNDO_LIMIT) this.before.shift();
  }
  undo() { this.pgm.data = this.before.pop() ?? this.pgm.data; }

  /** 화소 자리에 출발 위치. 방향은 그대로 */
  placeStart(x: number, y: number) {
    this.start = { ...this.toWorld(x, y), yaw: this.start?.yaw ?? 0 };
    this.startChanged = true;
  }
  /** 출발 위치가 그 화소를 바라본다 */
  turnStart(x: number, y: number) {
    const { start } = this, to = this.toWorld(x, y);
    if (start) start.yaw = Math.atan2(to.y - start.y, to.x - start.x);
  }

  /** map.yaml 의 resolution (m) · origin */
  geometry() {
    const resolution = Number(this.yaml.match(/^resolution:\s*([-\d.eE+]+)/m)?.[1]) || 0.05;
    const [x, y] = this.yaml.match(/^origin:\s*\[([^\]]*)\]/m)?.[1].split(',').map(Number) ?? [];
    return { resolution, x: x || 0, y: y || 0 };
  }
  /** map 좌표의 화소 자리. PGM 의 첫 행이 위쪽 = 가장 큰 y */
  toPixel({ x, y }: { x: number; y: number }) {
    const at = this.geometry();
    return { x: (x - at.x) / at.resolution - 0.5, y: this.pgm.height - (y - at.y) / at.resolution - 0.5 };
  }
  private toWorld(x: number, y: number) {
    const at = this.geometry();
    return { x: at.x + (x + 0.5) * at.resolution, y: at.y + (this.pgm.height - y - 0.5) * at.resolution };
  }
}
