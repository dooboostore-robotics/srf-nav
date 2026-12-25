import { tr } from '../i18n.js';
import { drawSlamConfig, watchSlamConfig } from './slam_config.js';  // srf-map
import { button, buttonRow, row, setLevel } from './util.js';

export function init(host) {
  // SLAM 시작/정지 · 충돌 토글 = 대상 모두에게. 지도 (불러오기 · 저장 …) 는 srf-map 의 maps.js
  const body = host.addPanel('SLAM', { route: 'targets' });
  const mode = row(body, 'SLAM');
  const collision = row(body, tr('srf-nav.slam.collision_monitor_2'));
  // 대상이 여럿이면 로봇마다 한 줄 (SLAM 상태) — 위 칸들은 기준 ★ 것
  const perTarget = document.createElement('div');
  perTarget.className = 'muted';
  perTarget.style.cssText = 'font-size:11px;white-space:pre;margin:2px 0 6px';
  body.append(perTarget);
  const slamOf = new Map();  // 꼬리표 → slam_status
  const renderPerTarget = () => {
    const targets = host.targets?.() ?? [];
    perTarget.hidden = targets.length < 2;
    perTarget.textContent = targets.map((origin) => `${origin === host.reference() ? '★' : '·'} ${host.appLabel(origin)}  ${slamOf.get(origin) || '-'}`).join('\n');
  };
  host.onTopic('slam_status', (message, origin) => { slamOf.set(origin, String(message.data || 'idle')); renderPerTarget(); }, { allOrigins: true });
  window.addEventListener('app-targets', renderPerTarget);
  // 대상 모두에게 같은 rpc — 실패한 로봇만 모아 알린다
  const toTargets = async (method, params, ok = () => true) => {
    const replies = await host.rpcTargets(method, params);
    const failed = replies.filter((reply) => reply.error || !ok(reply.value));
    if (failed.length) throw new Error(failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')}: ${reply.error?.message || JSON.stringify(reply.value)}`).join(' · '));
    return replies;
  };

  const buttons = buttonRow(body);
  let slamMode = 'idle';
  const slamButton = button(buttons, tr('srf-nav.slam.start_slam'), async () => {
    const target = slamMode === 'mapping' ? 'idle' : 'mapping';
    setLevel(mode, `slam_mode: ${target}`, 'warn');  // 먼저: 답보다 slam_status 가 먼저 올 수 있다
    try {
      await toTargets('map/slam_mode', { mode: target }, (value) => value.ok);
    } catch (error) {
      setLevel(mode, tr('srf-nav.slam.slam_mode_not_changed_2', error.message), 'bad');
    }
  });
  function updateSlamButton() {
    const running = slamMode === 'mapping';
    slamButton.textContent = running ? tr('srf-nav.slam.stop_slam') : tr('srf-nav.slam.start_slam');
    slamButton.className = running ? 'danger' : '';
  }
  let collisionEnabled = true;
  const collisionButton = button(buttons, tr('srf-nav.slam.collision_monitor_on'), async () => {
    const next = !collisionEnabled;
    try {
      await toTargets('params/set', { node: 'collision_monitor', parameters: { enabled: next } },
        (value) => value.results?.every((item) => item.successful));
      collisionEnabled = next;
      updateCollisionButton();
    } catch (error) {
      setLevel(collision, tr('srf-nav.slam.collision_monitor_not_changed_2', error.message), 'bad');
    }
  }, 'primary');
  function updateCollisionButton() {
    collisionButton.textContent = collisionEnabled ? tr('srf-nav.slam.collision_monitor_on') : tr('srf-nav.slam.collision_monitor_off');
    collisionButton.className = collisionEnabled ? 'primary' : 'danger';
  }

  host.onTopic('slam_status', (message) => {
    slamMode = message.data || 'idle';
    setLevel(mode, slamMode, slamMode === 'mapping' ? 'ok' : '');
    updateSlamButton();  // 이미 매핑 중이면 버튼이 Stop SLAM 으로 보여야 한다
  });
  host.onTopic('collision_status', (message) => {
    const match = String(message.data || '').match(/enabled=([01])/);
    if (match) {
      collisionEnabled = match[1] === '1';
      updateCollisionButton();
      setLevel(collision, collisionEnabled ? tr('srf-nav.slam.on') : tr('srf-nav.slam.off'), collisionEnabled ? 'ok' : 'warn');
    } else {
      setLevel(collision, message.data || '-');
    }
  });
  // 보는 로봇을 바꾸면 앞 로봇의 값을 지운다 — 새 로봇의 마지막 값은 코어가 곧 다시 준다
  window.addEventListener('app-reference', () => {
    slamMode = 'idle';
    for (const node of [mode, collision]) setLevel(node, '-');
    updateSlamButton();
  });
  updateCollisionButton();

  const setup = document.createElement('div');
  body.append(setup);
  watchSlamConfig(host, body, (config) => {
    drawSlamConfig(setup, config);
    const waiting = Boolean(config?.nodes.length) && !config.started;  // 노드가 아직 없다: 시작은 그 앱의 단추로
    slamButton.disabled = waiting;
    slamButton.title = waiting ? tr('srf-nav.slam.this_app_has_not_started') : '';
  });
}
