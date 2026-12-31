import { SlamConfigReader, type SlamConfigHost } from 'srf-map';
import { tr } from 'srf-viz/i18n';
import { TargetLines } from '../TargetLines.ts';
import defineSlamPanel, { type SlamPanel } from './SlamPanel.ts';

export type SlamHost = {
  subscribe(name: 'slam_status' | 'collision_status', callback: (message: SrfViz.Messages[2], origin: string) => void, options?: SrfViz.TopicOptions): () => void;
} & SlamConfigHost;

/** SLAM 시작 · 정지와 충돌 감시 켜고 끄기 (대상 모두에게), 지금 SLAM 구성. 지도 (불러오기 · 저장 …) 는 srf-map */
export class SlamPlugin implements SrfViz.PluginDefinition {
  private readonly panel: SlamPanel;
  readonly menu: SrfViz.PluginMenu<SlamPanel>;

  constructor(private readonly host: SlamHost) {
    const { window } = host, panel = this.panel = window.document.createElement(defineSlamPanel(window)) as SlamPanel;
    const config = new SlamConfigReader(host, (now) => panel.showConfig(now));
    panel.toTargets = (method, params, ok) => this.toTargets(method, params, ok);
    this.menu = { title: 'SLAM', route: 'targets', factory: panel, connected: () => config.start(), disconnected: () => config.stop() };
    new TargetLines(host, 'slam_status', 'idle', (lines) => panel.showTargets(lines));
    host.subscribe('slam_status', ({ data }) => panel.showMode(data || 'idle'));
    host.subscribe('collision_status', ({ data }) => panel.showCollision(String(data || '')));
    host.references.subscribe(() => panel.clear());
  }

  /** 대상 모두에게 같은 서비스. 실패한 로봇만 모아 던진다 */
  private async toTargets<T>(method: string, params: object, ok: (value: T) => boolean | undefined) {
    const { host } = this, replies = await host.callServiceToTargets<T>(method, params), failed = replies.filter((reply) => reply.error || !ok(reply.value!));
    if (failed.length) throw new Error(failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')}: ${reply.error?.message || JSON.stringify(reply.value)}`).join(' · '));
  }
}
