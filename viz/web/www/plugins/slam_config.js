// 지금 앱에 적용된 SLAM 구성 (RPC slam/config, C++ core/slam_config.hpp): 도는 노드 · 플러그인 · 켜진 기능 · 받는 값 · 내는 값과 Hz.
//   이름표를 여기에 박지 않는다 — 라이다 앱이면 라이다가 나온다. SLAM / Map 패널과 앱의 패널 (예: rgbd-slam 의 SLAM Test) 이 같이 쓴다
import { tr } from '../i18n.js';
import { fillControl, FillChoice } from './fill_choice.js';
import { element } from './util.js';

// body 가 보이는 동안 2 초마다 묻는다. draw(구성 | null = 모른다: 앱이 없거나 옛 게이트웨이). 돌려주는 것: 지금 다시 읽기
export function watchSlamConfig(host, body, draw) {
  let turn = 0, known = true;
  const read = async (fresh = false) => {
    if (!known) return;
    const mine = ++turn, app = host.reference?.() || '';
    const config = await host.rpc('slam/config', { app, fresh }).catch((error) => {
      if (/unknown method/.test(error?.message ?? error)) known = false;  // 옛 게이트웨이: 새로고침 전까지 다시 묻지 않는다
      return null;
    });
    if (mine === turn) draw(config);
  };
  const tick = () => { if (body.offsetParent !== null) read(); };
  setInterval(tick, 2000);
  window.addEventListener('robot-focus', () => { ++turn; draw(null); tick(); });
  tick();
  return () => read(true);
}

const short = (name) => name.slice(name.lastIndexOf(':') + 1);  // srf_cartographer::VisualLoopCloser → VisualLoopCloser (다 적힌 이름은 도움말에)
const hertz = (hz) => (hz === undefined ? '– Hz' : `${hz < 9.95 ? +hz.toFixed(1) : Math.round(hz)} Hz`);

function line(left, right, color, title = '') {
  const row = element('div');
  row.style.cssText = 'display:grid;grid-template-columns:minmax(0,1fr) auto;gap:2px 10px;padding:3px 0';
  const name = element('span', '', left), value = element('span', '', right);
  name.style.overflowWrap = 'anywhere';
  value.style.cssText = `text-align:right;font-variant-numeric:tabular-nums;color:${color}`;
  row.title = title;
  row.append(name, value);
  return row;
}

function topics(head, list, started, slow) {
  const out = [];
  const main = list.filter((topic) => !topic.minor), rest = list.filter((topic) => topic.minor);
  if (list.length) out.push(Object.assign(element('div', 'muted', head), { style: 'font-size:11px;padding-top:6px' }));
  for (const topic of main) {
    const bad = started && slow && topic.hz !== undefined && topic.hz < slow;
    const row = line(topic.topic, !topic.on ? tr('off') : started || topic.hz !== undefined ? hertz(topic.hz) : '', bad ? 'var(--bad)' : topic.hz > 0 ? 'var(--accent)' : 'var(--muted)',
      started && topic.hz === undefined ? `${topic.type} · ${tr('Hz unknown: nobody in this app receives it')}` : topic.type);
    if (topic.note) {
      const note = element('div', '', topic.note);
      note.style.cssText = `grid-column:1/-1;font-size:12px;color:${topic.attention ? 'var(--warn)' : 'var(--muted)'}`;
      row.append(note);
    }
    out.push(row);
  }
  if (rest.length) out.push(Object.assign(element('div', 'muted', `${tr('others')}: ${rest.map((topic) => topic.topic).join(' · ')}`), { style: 'font-size:11px;overflow-wrap:anywhere' }));
  return out;
}

// slow: 위치 (odom) 를 내는 노드의 값이 이 Hz 아래면 빨갛게 (손에 든 카메라: 장 사이가 벌어지면 돌기를 놓친다)
export function drawSlamConfig(into, config, { slow = 0 } = {}) {
  into.replaceChildren();
  if (!config) return;
  const head = element('div', '', config.nodes.length ? tr('Setup in use') : tr('This app has no SLAM node'));
  head.style.cssText = 'font-weight:600;padding-top:10px';
  if (config.nodes.length && !config.started) {
    const waiting = element('span', '', ` · ${tr('not started')}`);
    waiting.style.color = 'var(--warn)';
    head.append(waiting);
    head.title = tr('It starts with this setup. Hz: what comes in now');
  }
  into.append(head);
  for (const node of config.nodes) {
    const box = element('div');
    box.style.cssText = 'border-top:1px solid var(--line);margin-top:6px;padding-top:6px';
    const title = element('div', '', `${tr(node.role)} `);
    title.style.fontWeight = '600';
    const name = element('span', 'muted', node.name);
    name.style.fontWeight = '400';
    title.append(name);
    box.append(title);
    for (const plugin of node.plugins) box.append(line(plugin.slot, short(plugin.name) || tr('none'), 'var(--text)', [plugin.name, plugin.description].filter(Boolean).join(' — ')));
    if (node.features.length) box.append(Object.assign(element('div', '', `${tr('on')}: ${node.features.join(' · ')}`), { style: 'font-size:12px;overflow-wrap:anywhere;padding:3px 0' }));
    for (const note of node.notes) box.append(Object.assign(element('div', '', note), { style: 'font-size:12px;color:var(--warn);padding:3px 0' }));
    const limit = node.outputs.some((topic) => topic.topic === 'odom') ? slow : 0;
    box.append(...topics(tr('Receives'), node.inputs, config.started, limit), ...topics(tr('Publishes'), node.outputs, config.started, limit));
    into.append(box);
  }
}

const HELP_3D = tr('Fills the holes of the 3D faces made when the map is saved (surface.ply). The faces on the screen now stay ("Fill holes" of the 3D map is for those). The settings file stays as it is');
const HELP_2D = tr('What to do in the saved 2D map with cells nobody saw. A map drawn from the 3D faces is for looking at: do not let the robot plan on it. The settings file stays as it is');
const numeric = (value) => Number(value) > 0;

// 2D 의 칸 (fillControl 이 부르는 셋만): none · surface · 설정이 지름이면 그것도
class Fill2d {
  constructor(value, initial) { this.value = value; this.initial = initial; }
  shown() { return this.value; }
  diameter() { return [this.value, this.initial].find(numeric) ?? '0.15'; }
  choices() {
    const list = [['none', tr('Seen only')], ['surface', tr('Drawn from the 3D faces')]];
    if (numeric(this.value) || numeric(this.initial)) list.splice(1, 0, ['small', tr('Clears small unknown spots only')]);
    const from = numeric(this.initial) ? 'small' : this.initial;
    return list.map(([key, label]) => [key, key === from ? tr('%s (from the settings file)', label) : label]);
  }
}

// 저장할 때의 채우기 두 칸: 값의 주인은 노드 (시작 전이면 앱) 라 늘 그 값을 보인다. 돌려주는 것: 구성이 올 때마다 부를 render
export function saveFill(host, parent, refresh) {
  const box = element('div'), title = element('div', '', tr('Filling when saving')), none = element('div', 'muted');
  title.style.cssText = 'font-weight:600;padding:10px 0 4px';
  none.style.fontSize = '12px';
  box.append(title, none);
  box.hidden = true;
  parent.append(box);
  let node = '';
  const control = (label, help, name) => {
    const one = { error: '', ...fillControl(box, label, help, async (value) => {
      one.busy(true);
      const replies = await host.rpcTargets('params/set', { node, parameters: { [name]: value } });  // 대상 모두에게 (start SLAM 과 같다)
      one.busy(false);
      one.error = replies.map(({ origin, value: answer, error }) => {
        const result = answer?.results?.[0];
        return result?.successful ? '' : `${host.robotLabel(origin) || 'robot'}: ${error?.message || result?.reason || tr('no answer')}`;
      }).filter(Boolean).join(' · ');
      refresh();
    }) };
    one.line.style.cssText = 'display:block;padding:3px 0';
    return one;
  };
  const solid = control(tr('3D faces'), HELP_3D, 'fill_holes_3d'), flat = control(tr('2D map'), HELP_2D, 'fill_holes_2d');
  window.addEventListener('robot-focus', () => { for (const one of [solid, flat]) one.error = '', one.reset(); });
  return (config) => {
    const save = config?.save;
    box.hidden = !save;
    if (!save) return;
    node = save.node;
    title.textContent = config.started ? tr('Filling when saving') : `${tr('Filling when saving')} · ${tr('used for the next SLAM')}`;
    none.textContent = save.faces ? '' : tr('This app makes no 3D faces when saving (map_mesh_memory_mb 0)');
    solid.line.hidden = flat.line.hidden = !save.faces;
    const fill = new FillChoice();
    fill.read(save.fill_3d, save.initial_3d);
    solid.render(fill, solid.error);
    flat.render(new Fill2d(save.fill_2d, save.initial_2d), flat.error || (save.fill_2d === 'surface' ? tr('only faces the camera saw') : ''));
  };
}
