import { drawSlamConfig, saveFill, watchSlamConfig } from './slam_config.js';
import { button, buttonRow, row, select, setLevel } from './util.js';

export function init(host) {
  // SLAM 시작/정지 · load · unload · 충돌 토글 = 대상 모두에게, save · delete · 지도 복사 = 기준 ★ 에게만
  const body = host.addPanel('SLAM / Map', { route: 'targets', routeNote: 'save · delete · 복사는 ★ 에게만' });
  let lastLoadedToast = '';
  const mode = row(body, 'SLAM');
  const loadedName = row(body, 'loaded map');
  const mapStatus = row(body, 'map');
  const collision = row(body, 'collision');
  // 대상이 여럿이면 로봇마다 한 줄 (SLAM 상태 · 불러온 지도) — 위 칸들은 기준 ★ 것
  const perTarget = document.createElement('div');
  perTarget.className = 'muted';
  perTarget.style.cssText = 'font-size:11px;white-space:pre;margin:2px 0 6px';
  body.append(perTarget);
  const slamOf = new Map();  // 꼬리표 → slam_status
  const mapOf = new Map();   // 꼬리표 → map_name
  const renderPerTarget = () => {
    const targets = host.targets?.() ?? [];
    perTarget.hidden = targets.length < 2;
    perTarget.textContent = targets.map((origin) => `${origin === host.reference() ? '★' : '·'} ${host.robotLabel(origin)}  ${slamOf.get(origin) || '-'}  ${mapOf.get(origin) || ''}`).join('\n');
  };
  host.onTopic('slam_status', (message, origin) => { slamOf.set(origin, String(message.data || 'idle')); renderPerTarget(); }, { allOrigins: true });
  host.onTopic('map_name', (message, origin) => { mapOf.set(origin, String(message.data || '')); renderPerTarget(); }, { allOrigins: true });
  window.addEventListener('robot-targets', renderPerTarget);
  // 대상 모두에게 같은 rpc — 실패한 로봇만 모아 알린다
  const toTargets = async (method, params, ok = () => true) => {
    const replies = await host.rpcTargets(method, params);
    const failed = replies.filter((reply) => reply.error || !ok(reply.value));
    if (failed.length) throw new Error(failed.map((reply) => `${host.robotLabel(reply.origin) || 'robot'}: ${reply.error?.message || JSON.stringify(reply.value)}`).join(' · '));
    return replies;
  };

  const mapRow = document.createElement('div');
  mapRow.className = 'field';
  const mapLabel = document.createElement('label');
  mapLabel.textContent = 'map';
  const mapSelect = document.createElement('select');
  mapRow.append(mapLabel, mapSelect);
  mapSelect.title = '이름 · origin/id — origin: 처음 만든 지도 (안 바뀐다), id: 고칠 때마다 새로';
  body.append(mapRow);
  // map 목록 = 지금 고른 로봇 것만. 다른 로봇의 지도는 아래 "import" 로 이 로봇에 한 벌 복사해 온다
  const mapLists = new Map();  // 로봇 꼬리표 → 지도 이름들 (그 로봇의 map_list) — import 팝업이 쓴다
  // 로봇 꼬리표 → {지도 이름: {origin, id}} (같은 map_list 에서). origin = 처음 만들 때 정해 안 바뀐다 (같은 계보), id = 고칠 때마다 새로
  //   origin · id 가 같으면 같은 내용의 지도, origin 만 같으면 같은 지도에서 갈라진 것
  const mapIds = new Map();
  const idsOf = (origin, name) => (mapIds.get(origin) ?? mapIds.get(''))?.[name];
  const idText = (origin, name) => { const ids = idsOf(origin, name); return ids?.id ? ` · ${(ids.origin || '').slice(0, 6)}/${ids.id.slice(0, 6)}` : ''; };
  const idLong = (origin, name) => { const ids = idsOf(origin, name); return ids?.id ? ` · origin ${(ids.origin || '').slice(0, 6)} · id ${ids.id.slice(0, 6)}` : ''; };
  const manyRobots = () => (host.robots?.() ?? []).length > 1;
  const focusTag = () => host.focusRobot?.() || '';
  const robotTag = (origin) => host.robotLabel?.(origin) || origin;
  function renderMapList() {
    const current = mapSelect.value;
    mapSelect.replaceChildren(new Option('(select map)', ''));
    for (const name of mapLists.get(focusTag()) ?? mapLists.get('') ?? []) mapSelect.append(new Option(name + idText(focusTag(), name), name));
    if ([...mapSelect.options].some((option) => option.value === current)) mapSelect.value = current;
  }
  mapSelect.addEventListener('change', () => {
    if (mapSelect.value) {
      host.toast(`map 선택: ${mapSelect.value} — load를 눌러 적용`);
    }
  });

  // 다른 로봇에서 지도를 가져온다: 로봇 (지금 로봇 빼고) → 그 로봇의 지도 → 저장 이름 → 이 로봇에 한 벌 복사 (원본은 그대로)
  function importMap() {
    const here = focusTag();
    const others = (host.robots?.() ?? []).filter((robot) => robot.origin !== here);
    if (!here && manyRobots()) { host.toast('지도를 받을 로봇을 먼저 고른다 (위 "로봇")'); return; }
    if (!others.length) { host.toast('가져올 다른 로봇이 없다'); return; }
    const overlay = document.createElement('div');
    overlay.style.cssText = 'position:fixed;inset:0;background:rgba(0,0,0,.55);z-index:1000;display:flex;align-items:center;justify-content:center';
    const box = document.createElement('div');
    box.style.cssText = 'background:var(--panel,#10151d);border:1px solid var(--line,#2a3342);border-radius:8px;padding:16px;width:min(380px,92vw);display:grid;gap:10px;color:inherit';
    const field = (label, node) => { const f = document.createElement('div'); f.className = 'field'; const l = document.createElement('label'); l.textContent = label; f.append(l, node); box.append(f); return node; };
    const title = document.createElement('div');
    title.textContent = `다른 로봇의 지도를 ${robotTag(here)} 로 복사`;
    title.style.fontWeight = '600';
    box.append(title);
    const robotPick = field('로봇', document.createElement('select'));
    for (const robot of others) robotPick.append(new Option(robotTag(robot.origin), robot.origin));
    const mapPick = field('지도', document.createElement('select'));
    const nameInput = field('저장 이름', document.createElement('input'));
    const status = document.createElement('div');
    status.className = 'muted';
    box.append(status);
    let edited = false;
    nameInput.addEventListener('input', () => { edited = true; });
    // 기본 이름 = 원본 지도 이름 그대로 (이 로봇에 이미 있으면 -2, -3 …). 어디서 왔는지는 origin id 가 말해 준다
    const suggest = () => {
      if (edited) return;
      const mine = mapLists.get(here) ?? mapLists.get('') ?? [];
      let name = mapPick.value;
      for (let n = 2; name && mine.includes(name); n += 1) name = `${mapPick.value}-${n}`;
      nameInput.value = name || '';
    };
    const fill = () => {
      mapPick.replaceChildren(...(mapLists.get(robotPick.value) ?? []).map((name) => new Option(name + idText(robotPick.value, name), name)));
      status.textContent = mapPick.options.length ? '' : '그 로봇에 지도가 없다';
      suggest();
    };
    robotPick.addEventListener('change', fill);
    mapPick.addEventListener('change', suggest);
    fill();
    const actions = buttonRow(box);
    const close = () => overlay.remove();
    const copy = async (use) => {
      const as = nameInput.value.trim();
      if (!mapPick.value) { status.textContent = '복사할 지도를 고른다'; return; }
      if (!as || /[\\/]/.test(as)) { status.textContent = '저장 이름이 없거나 / 가 들어 있다'; return; }
      if ((mapLists.get(here) ?? mapLists.get('') ?? []).includes(as) && !window.confirm(`"${as}" 가 이미 있다. 덮어쓸까?`)) return;
      for (const node of actions.querySelectorAll('button')) node.disabled = true;
      status.textContent = '복사하는 중 ... (큰 지도는 시간이 걸린다)';
      try {
        host.noteReferenceOnly('지도 복사');
        const copied = await host.rpc('map/copy', { from: robotPick.value, name: mapPick.value, as }, 3600000);  // 답이 없는 로봇은 게이트웨이가 알린다: 큰 지도 · 느린 와이파이를 여기서 끊지 않는다
        if (!copied.ok) throw new Error(copied.message || '');
        // 복사한 지도를 목록에서 골라 둔다 — "복사하고 사용" 이면 바로 load
        if (![...mapSelect.options].some((option) => option.value === as)) mapSelect.append(new Option(as, as));
        mapSelect.value = as;
        if (use) {
          const response = await host.rpc('map/load', { name: as });
          if (response.result !== 0) throw new Error(`load 실패 (${response.result})`);
        }
        host.toast(`${robotTag(robotPick.value)} 의 ${mapPick.value} → "${as}" ${use ? '복사하고 불러왔다' : '복사했다 — load 를 누르면 쓴다'}`);
        close();
      } catch (error) {
        status.textContent = `실패: ${error.message}`;
        for (const node of actions.querySelectorAll('button')) node.disabled = false;
      }
    };
    button(actions, '복사하고 사용', () => copy(true), 'primary');
    button(actions, '복사만', () => copy(false));
    button(actions, '취소', close);
    overlay.addEventListener('pointerdown', (event) => { if (event.target === overlay) close(); });
    overlay.append(box);
    document.body.append(overlay);
  }

  // 지도 칸 바로 아래: 다른 로봇의 지도를 이 로봇으로 복사해 온다 (로봇이 여럿일 때만)
  const importRow = buttonRow(body);
  const importButton = button(importRow, '다른 로봇에서 지도 복사해 오기', () => importMap());
  importButton.style.width = '100%';
  const syncImport = () => { importRow.hidden = !manyRobots(); };
  syncImport();

  const buttons = buttonRow(body);
  let slamMode = 'idle';
  let loadedMap = '';
  const slamButton = button(buttons, 'start SLAM', async () => {
    const target = slamMode === 'mapping' ? 'idle' : 'mapping';
    try {
      await toTargets('map/slam_mode', { mode: target }, (value) => value.ok);
      setLevel(mode, `slam_mode: ${target}`, 'warn');
    } catch (error) {
      setLevel(mode, `slam_mode 실패: ${error.message}`, 'bad');
    }
  });
  function updateSlamButton() {
    const running = slamMode === 'mapping';
    slamButton.textContent = running ? 'stop SLAM' : 'start SLAM';
    slamButton.className = running ? 'danger' : '';
  }
  button(buttons, 'load', async () => {
    if (!mapSelect.value) { host.toast('map을 고른다'); return; }
    const name = mapSelect.value;
    try {
      await toTargets('map/load', { name }, (value) => value.result === 0);
    } catch (error) {
      setLevel(mapStatus, `load 실패: ${error.message}`, 'bad');
    }
  });
  button(buttons, 'unload', async () => {
    try {
      await toTargets('map/unload', {});
    } catch (error) {
      setLevel(mapStatus, `unload 실패: ${error.message}`, 'bad');
    }
  });
  // 저장/삭제는 로봇 링크가 잠깐 끊겨도 유실되지 않게 몇 번 재시도한다.
  async function sendPending(kind, name) {
    const method = kind === 'save' ? 'map/save' : 'map/delete';
    host.noteReferenceOnly(kind === 'save' ? '지도 저장' : '지도 삭제');
    setLevel(mapStatus, kind === 'save' ? `saving ${name} ...` : `deleting ${name} ...`, 'warn');
    for (let tries = 1; tries <= 3; tries += 1) {
      try {
        const response = await host.rpc(method, { name });
        if (response.result) {
          if (response.message) setLevel(mapStatus, `saved ${name} — ${response.message}`, 'warn');
          return;
        }
      } catch (error) {
        if (tries === 3) {
          setLevel(mapStatus, `${kind} 실패: ${name} (${error.message})`, 'bad');
          return;
        }
      }
      if (tries < 3) await new Promise((resolve) => setTimeout(resolve, 1000));
    }
    setLevel(mapStatus, `${kind} 실패: ${name}`, 'bad');
  }
  button(buttons, 'save', () => {
    const name = window.prompt('map 이름', `map_${new Date().toISOString().slice(0, 16).replace(/[:T]/g, '')}`);
    if (name) sendPending('save', name.trim());
  });
  button(buttons, 'delete', () => {
    const name = mapSelect.value;
    if (!name) {
      host.toast('삭제할 map을 먼저 고른다');
      return;
    }
    if (!window.confirm(`map "${name}" 을(를) 삭제할까?`)) return;
    sendPending('delete', name);
  }, 'danger');
  let collisionEnabled = true;
  const collisionButton = button(buttons, 'collision ON', async () => {
    const next = !collisionEnabled;
    try {
      await toTargets('params/set', { node: 'collision_monitor', parameters: { enabled: next } },
        (value) => value.results?.every((item) => item.successful));
      collisionEnabled = next;
      updateCollisionButton();
    } catch (error) {
      setLevel(collision, `collision 실패: ${error.message}`, 'bad');
    }
  }, 'primary');
  function updateCollisionButton() {
    collisionButton.textContent = collisionEnabled ? 'collision ON' : 'collision OFF';
    collisionButton.className = collisionEnabled ? 'primary' : 'danger';
  }

  host.onTopic('slam_status', (message) => {
    slamMode = message.data || 'idle';
    setLevel(mode, slamMode, slamMode === 'mapping' ? 'ok' : '');
    updateSlamButton();  // 이미 매핑 중이면 버튼이 'stop SLAM'으로 보여야 한다
  });
  host.onTopic('map_name', (message) => {
    const name = String(message.data || '');
    loadedMap = name;
    setLevel(loadedName, name ? name + idLong(focusTag(), name) : '(없음)', name ? 'ok' : '');
    mapSelect.value = name;
  });
  host.onTopic('map_status', (message) => {
    const text = message.data || '-';
    setLevel(mapStatus, text);
    // 지도 load 직후에는 지도 전체가 보이게 맞춘다 (새로고침 없이 바로 보이도록)
    if (text.startsWith('loaded ')) {
      if (host.fitMap) host.fitMap();
      // 래치 메시지가 재전송될 때마다 토스트가 반복되지 않게 한 번만
      if (lastLoadedToast !== text) {
        lastLoadedToast = text;
      }
    }
  });
  host.onTopic('map_list', (message, origin) => {  // 모든 로봇의 목록 (한 대면 그 로봇 것): [{name, origin, id}, ...]
    let maps;
    try { maps = JSON.parse(String(message.data || '[]')); } catch { return; }
    if (!Array.isArray(maps)) return;
    mapLists.set(origin || '', maps.map((map) => map.name).filter(Boolean));
    mapIds.set(origin || '', Object.fromEntries(maps.map((map) => [map.name, { origin: map.origin, id: map.id }])));
    renderMapList();
    if (loadedMap) setLevel(loadedName, loadedMap + idLong(focusTag(), loadedMap), 'ok');
  }, { allOrigins: true });
  setInterval(() => { renderMapList(); syncImport(); }, 2000);  // 로봇이 붙고 떨어지거나 보는 로봇이 바뀌면 다시
  host.onTopic('collision_status', (message) => {
    const match = String(message.data || '').match(/enabled=([01])/);
    if (match) {
      collisionEnabled = match[1] === '1';
      updateCollisionButton();
      setLevel(collision, collisionEnabled ? 'ON' : 'OFF', collisionEnabled ? 'ok' : 'warn');
    } else {
      setLevel(collision, message.data || '-');
    }
  });
  // 보는 로봇을 바꾸면 앞 로봇의 값을 지운다 — 새 로봇의 마지막 값은 코어가 곧 다시 준다
  window.addEventListener('robot-focus', () => {
    slamMode = 'idle';
    for (const node of [mode, loadedName, mapStatus, collision]) setLevel(node, '-');
    renderMapList();
    updateSlamButton();
  });
  updateCollisionButton();

  const setup = document.createElement('div');
  let refresh = () => {};
  const renderFill = saveFill(host, body, () => refresh());
  body.append(setup);
  refresh = watchSlamConfig(host, body, (config) => {
    renderFill(config);
    drawSlamConfig(setup, config);
    const waiting = Boolean(config?.nodes.length) && !config.started;  // 노드가 아직 없다: 시작은 그 앱의 단추로
    slamButton.disabled = waiting;
    slamButton.title = waiting ? '이 앱은 SLAM 을 아직 띄우지 않았다 — 앱의 [시작] 으로 켠다' : '';
  });
}
