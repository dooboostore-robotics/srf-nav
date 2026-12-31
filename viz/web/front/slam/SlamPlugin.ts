import { watchSlamConfig } from 'srf-map';
import { tr } from 'srf-viz/i18n';
import { TargetLines } from '../TargetLines.ts';
import defineSlamPanel, { type SlamPanel } from './SlamPanel.ts';

export type SlamHost = {
  onTopic(name: 'slam_status' | 'collision_status', callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void;
} & Parameters<typeof watchSlamConfig>[0];

/** SLAM 시작 · 정지와 충돌 감시 켜고 끄기 (대상 모두에게), 지금 SLAM 구성. 지도 (불러오기 · 저장 …) 는 srf-map */
export class SlamPlugin implements SrfViz.PluginDefinition {
  private readonly panel: SlamPanel;
  private watching = false;
  readonly menu: SrfViz.PluginMenu<SlamPanel>;

  constructor(private readonly host: SlamHost) {
    const { window } = host, panel = this.panel = window.document.createElement(defineSlamPanel(window)) as SlamPanel;
    panel.toTargets = (method, params, ok) => this.toTargets(method, params, ok);
    this.menu = { title: 'SLAM', route: 'targets', factory: panel, connected: () => this.watch() };
    new TargetLines(host, 'slam_status', 'idle', (lines) => panel.showTargets(lines));
    host.onTopic('slam_status', ({ data }) => panel.showMode(data || 'idle'));
    host.onTopic('collision_status', ({ data }) => panel.showCollision(String(data || '')));
    host.references.subscribe(() => panel.clear());
  }

  /** 처음 열릴 때 한 번: watchSlamConfig 가 칸이 보이는 동안만 묻는다 */
  private watch() {
    if (this.watching) return;
    this.watching = true;
    watchSlamConfig(this.host, this.panel.parentElement!, (config) => this.panel.showConfig(config));
  }

  /** 대상 모두에게 같은 rpc. 실패한 로봇만 모아 던진다 */
  private async toTargets<T>(method: string, params: object, ok: (value: T) => boolean | undefined) {
    const { host } = this, replies = await host.rpcTargets<T>(method, params), failed = replies.filter((reply) => reply.error || !ok(reply.value!));
    if (failed.length) throw new Error(failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')}: ${reply.error?.message || JSON.stringify(reply.value)}`).join(' · '));
  }
}
