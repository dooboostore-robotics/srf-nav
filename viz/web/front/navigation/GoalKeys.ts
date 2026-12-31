import type { Goals } from './Goals.ts';

/** Enter = 놓아 둔 목표를 보낸다, Backspace = 마지막 경유점을 뺀다. 글을 적는 칸에서는 아니다 */
export class GoalKeys {
  constructor(private readonly window: SrfViz.Host['window'], private readonly goals: Goals) { window.addEventListener('keydown', (event) => this.press(event)); }

  private press(event: KeyboardEvent) {
    const { goals, window } = this, on = (...kinds: (new () => HTMLElement)[]) => kinds.some((kind) => event.target instanceof kind);
    if (on(window.HTMLInputElement, window.HTMLSelectElement, window.HTMLTextAreaElement)) return;
    if (event.key === 'Enter' && goals.last?.draft && !on(window.HTMLButtonElement)) {  // 단추의 Enter 는 그 단추를 누른다 ([취소 / 정지] 가 목표를 보내지 않게)
      event.preventDefault();
      goals.sendPlaced();
    } else if (event.key === 'Backspace' && goals.mode === 'waypoint' && goals.waypoints.length) {
      event.preventDefault();
      goals.back();
    }
  }
}
