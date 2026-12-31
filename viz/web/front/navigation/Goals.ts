import { InitialPose } from 'srf-map';
import { t, tr } from 'srf-viz/i18n';
import type { GoalAction, NavigationHost, Point, Waypoint } from './NavigationHost.ts';
import type { Mode } from './NavigationPanel.ts';

/** z 는 3D 탭에서 찍은 목표만 (없거나 0 = 지금 높이 그대로). draft = 놓아 두고 아직 안 보냈다 */
export type Goal = Waypoint & { preview?: boolean; z?: number; draft?: boolean };

const TWICE_MS = 600;  // 두 번 누르기

/** 고른 목표와 경유점, 그리고 그것을 로봇에게 보내는 일. 지도 도구가 채우고 패널이 보낸다: 로봇을 움직이는 것은 여기뿐이다 */
export class Goals {
  /** 지도를 누르면 무엇이 되나 */
  mode: Mode = '';
  last: Goal | null = null;
  waypoints: Waypoint[] = [];
  /** 누른 곳과 끌고 있는 곳 */
  pressed: Point & { cx: number; cy: number } | null = null;
  /** 3D 탭에서 끌고 있는 목표 */
  held: Goal & { z: number; kind: 'z' | 'yaw' | 'xy' } | null = null;
  private sentAt = -Infinity;
  private sent = 0;  // 보낸 이동 목표의 수. 그 뒤에 멈췄거나 다른 로봇을 골라도 는다

  /** told: 여기서 보낸 목표가 얼마나 남았나 (m, null = 끝났다), 왜 안 됐나, 연결이 끊겨 끝을 모른다 (로봇은 계속 갈 수 있다) */
  constructor(private readonly host: NavigationHost, private readonly changed: () => void, private readonly told: { left(distance: number | null): void; failed(why: string): void; lost(): void }) {}

  /** 켜 둔 것을 다시 고르면 끈다 */
  toggle(next: Mode) {
    const mode = this.mode === next ? '' : next;
    InitialPose.of(this.host).disarm();
    this.choose(mode);
  }
  choose(mode: Mode) {
    if (mode !== this.mode) this.pressed = null;  // 누른 채 모드가 바뀌면 그 누름은 없던 것: 놓을 때 로봇이 가지 않게
    this.mode = mode;
    this.changed();
  }

  /** 고르던 것을 모두 지운다: 정지한 뒤나 다른 로봇을 고른 뒤에 남은 것이 나가지 않게 */
  drop() {
    this.waypoints = [];
    this.last = this.held = this.pressed = null;
    this.sent++;
    this.told.left(null);
    this.choose('');
  }

  /** 지도에서 누른 것을 놓았다: 경유점은 쌓고, 목표는 바로 보낸다 */
  release() {
    const { pressed } = this;
    this.pressed = null;
    if (!pressed) return;
    const { x, y, cx, cy } = pressed, dx = cx - x, dy = cy - y;
    const yaw = dx * dx + dy * dy > 1e-4 ? Math.atan2(dy, dx) : 0;
    if (this.mode === 'waypoint') {
      this.waypoints.push({ x, y, yaw });
      this.changed();
    } else {
      this.send({ x, y, yaw, preview: this.mode === 'preview' });
      this.choose('');  // 한 번 보내면 끈다 (경유점은 계속)
    }
  }
  /** 마지막 경유점을 뺀다 */
  back() {
    this.waypoints.pop();
    this.changed();
  }

  /** [경로 미리보기] · [이동]: 3D 탭에 놓아 둔 목표가 있으면 보내고, 없으면 지도 누르기를 켠다 */
  single(preview: boolean) {
    if (this.last?.draft) this.sendPlaced(preview);
    else if (performance.now() - this.sentAt > TWICE_MS) this.toggle(preview ? 'preview' : 'move');  // 보낸 바로 뒤의 누름은 모드를 다시 켜지 않는다
  }
  /** 놓아 둔 목표를 보낸다. 미리보기면 놓인 채 남는다: 이어서 [이동] 으로 보낸다 */
  sendPlaced(preview = this.last?.preview) {
    const goal = this.last;
    if (!goal?.draft || this.held) return;  // 끄는 중에는 보내지 않는다
    this.send({ x: goal.x, y: goal.y, yaw: goal.yaw || 0, preview, z: goal.z });
    if (preview) this.last = { ...goal, preview, draft: true };
    else this.sentAt = performance.now();
    if (this.mode) this.choose('');
  }

  /** 거절되면 까닭을 던진다 */
  async sendWaypoints(preview: boolean) {
    this.host.noteReferenceOnly(t('srf-nav.navigation.waypoints_3'));
    await this.ask(preview ? 'nav/compute_path_through_poses' : 'nav/navigate_through_poses', { poses: this.waypoints.map(({ x, y, yaw }) => ({ x, y, yaw })) }, preview);
  }
  clearWaypoints() {
    this.waypoints = [];
    this.changed();
  }

  /** 대상 모두에게: 로봇마다 그 로봇의 이동 목표를 모두 (다른 패널 · App 이 보낸 것까지) */
  async cancel() {
    const { host } = this, replies = await host.cancelGoalToTargets<{ canceled?: boolean }>('nav/cancel'), failed = replies.filter((reply) => reply.error);
    if (failed.length) host.toast(t('srf-nav.navigation.cancel_failed', t((tr) => failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')} ${reply.error!.message}`).join(' · '))));
    return { ok: !failed.length, canceled: replies.some((reply) => reply.value?.canceled) };
  }

  /** 목표 하나를 보내고 끝까지 듣는다. 거절되면 까닭을 던진다 */
  private async ask(action: GoalAction, goal: object, preview: boolean) {
    const mine = preview ? this.sent : ++this.sent, isLast = () => mine === this.sent;  // 옛 목표의 소식은 버린다
    this.told.left(null);
    const { accepted, error, result } = await this.host.sendGoal(action, goal, { feedback: ({ distance_remaining: left }) => { if (isLast()) this.told.left(left); } });
    if (!accepted) throw new Error(error || tr('srf-nav.navigation.goal_rejected'));
    result.then(() => null, (failure: Error) => failure).then((failure) => {
      if (!isLast()) return;
      if (!preview) this.told.left(null);
      if (failure?.name === 'Disconnected') this.told.lost();
      else if (failure) this.told.failed(failure.message);
    });
  }

  private async send({ x, y, yaw, preview = false, z = 0 }: Goal) {
    const { host } = this;
    this.last = { x, y, yaw, preview, z };
    host.noteReferenceOnly(preview ? t('srf-nav.navigation.preview_path') : t('srf-nav.navigation.goal'));
    try {
      await this.ask(preview ? 'nav/compute_path_to_pose' : 'nav/navigate_to_pose', { x, y, yaw, z }, preview);
    } catch (error) {
      host.toast(`navigation: ${(error as Error).message}`);
    }
  }
}
