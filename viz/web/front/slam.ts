import { tr } from 'srf-viz/i18n';
import { watchSlamConfig } from 'srf-map';
import defineSlamPanel, { type SlamPanel } from './SlamPanel.ts';

type Text = SrfViz.Messages[2];
type SlamHost = { onTopic(name: 'slam_status' | 'collision_status', callback: (message: Text, origin: string) => void, options?: SrfViz.TopicOptions): () => void } & Parameters<typeof watchSlamConfig>[0];

export function slam(host: SlamHost) {
  // SLAM 시작/정지 · 충돌 토글 = 대상 모두에게. 지도 (불러오기 · 저장 …) 는 srf-map 의 maps.ts
  const body = host.addPanel('SLAM', { route: 'targets' });
  const panel = document.createElement(defineSlamPanel(window)) as SlamPanel;
  // 대상 모두에게 같은 rpc — 실패한 로봇만 모아 알린다
  panel.toTargets = async <T>(method: string, params: object, ok: (value: T) => boolean | undefined) => {
    const replies = await host.rpcTargets<T>(method, params);
    const failed = replies.filter((reply) => reply.error || !ok(reply.value!));
    if (failed.length) throw new Error(failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')}: ${reply.error?.message || JSON.stringify(reply.value)}`).join(' · '));
  };
  body.append(panel);

  const slamOf = new Map<string, string>();  // 꼬리표 → slam_status
  const showTargets = () => {
    const targets = host.targets();
    panel.showTargets(targets.length < 2 ? [] : targets.map((origin) => `${origin === host.reference() ? '★' : '·'} ${host.appLabel(origin)}  ${slamOf.get(origin) || '-'}`));
  };
  host.onTopic('slam_status', (message, origin) => { slamOf.set(origin, String(message.data || 'idle')); showTargets(); }, { allOrigins: true });
  window.addEventListener('app-targets', showTargets);
  host.onTopic('slam_status', (message) => panel.showMode(message.data || 'idle'));
  host.onTopic('collision_status', (message) => panel.showCollision(String(message.data || '')));
  window.addEventListener('app-reference', () => panel.clear());  // 새 로봇의 마지막 값은 코어가 곧 다시 준다
  watchSlamConfig(host, body, (config) => panel.showConfig(config));
}
