// 웹 Navigation 패널 (artifacts/viz/web/srf_nav.js) 을 진짜 Chrome 에서, host 만 흉내 내어: 정지했거나 다른 로봇을 고른 뒤에 앞에 고르던 것이 로봇을 움직이지 않는다.
//   node test_web.mjs <srf-viz 폴더> <srf-map 폴더> [srf_nav.js]
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const viz = resolve(process.argv[2]), map = resolve(process.argv[3]);
const nav = process.argv[4] ?? fileURLToPath(new URL('../../artifacts/viz/web/srf_nav.js', import.meta.url));
const { hasChrome, open } = await import(viz + '/tests/web/browser.mjs');
if (!hasChrome()) { console.log('no Chrome: skipped'); process.exit(0); }

// 브라우저 안에서 돈다. sent = 로봇에게 나간 것 [무엇, ★]
const PAGE = async () => {
  const sent = [], topics = {}, tools2 = [], tools3 = [], body = document.createElement('div'), wait = (ms) => new Promise((ok) => setTimeout(ok, ms));
  let star = 'A';
  const rpc = async (method) => {
    if (method === 'nav/list_plugins') return { loaded: [], available: [] };
    sent.push([method, star]);
    return { accepted: true, canceled: true };
  };
  document.body.append(body);
  const words = (what) => (typeof what === 'function' ? what(words) : String(what)), app = document.createElement('div');  // 글 파일이 없는 쪽: 글 대신 키가 보인다
  app.id = 'app';
  app.simpleApplication = { sim: () => ({ t: words, tr: words, say: (node, text, shown = 'textContent') => { node[shown] = words(text); return node; } }) };
  document.body.append(app);
  const told = () => { const all = new Set(); return { subscribe: (one) => { all.add(one); return { unsubscribe: () => all.delete(one) }; }, next: (value) => { for (const one of all) one(value); } }; };
  const references = told();
  const host = {
    window, references, targetChanges: told(), onTopic: (name, callback) => { (topics[name] ??= []).push(callback); }, addMapTool: (tool) => tools2.push(tool), add3dTool: (tool) => tools3.push(tool),
    rpc, rpcTargets: async (method) => [{ origin: star, value: await rpc(method) }], reference: () => star, targets: () => [star], appLabel: (origin) => origin,
    lookup: () => ({ z: 0 }), frameTransform: () => ({ x: 0, y: 0, yaw: 0 }), latest() {}, noteReferenceOnly() {}, toast() {}, addOverlay() {}, getParameters: async () => ({}),
    sendBinary: (topic) => sent.push([topic, star]), Writer: class { f64() {} str() {} result() { return []; } },
  };
  const { menu } = (await import('/srf_nav.js')).default.navigation(host), { factory: panel } = menu;
  body.append(panel);
  menu.connected(host, panel);
  await wait(50);
  const button = (key) => [...body.querySelectorAll('button')].find((b) => b.innerText.trim() === 'srf-nav.navigation.' + key);  const click = (key) => button(key).click();
  const tool = (tools) => tools.find((one) => one.active());
  const press2 = (up = true) => { const at = tool(tools2); at?.down({ x: 1, y: 2 }); if (up) at?.up(); return at; };
  const press3 = () => { const at = { x: 0, y: 0, onPlane: () => ({ x: 3, y: 4 }) }, one = tool(tools3); one.down(at, {}); one.up(at); };
  const choose = (name) => { star = name; dispatchEvent(new Event('app-reference')); references.next(name); for (const told of topics.slam_status) told({ data: 'localization' }, name); };
  const steps = {
    'Enter on the stop button': () => { click('go'); press3(); const stop = button('cancel_stop'); stop.focus(); if (stop.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true, cancelable: true }))) stop.click(); },
    'Enter with nothing focused sends the placed goal': () => { document.activeElement.blur(); click('go'); press3(); document.body.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true })); },
    'stop, then a press on the map': () => { click('go'); click('cancel_stop'); press2(); },
    'stop while the pose of the robot is chosen, then a press on the map': () => { [...body.querySelectorAll('button')].find((b) => b.innerText.trim() === 'srf-map.initial_pose.estimate').click(); click('cancel_stop'); press2(); },
    'Go twice on a placed goal, then a press on the map': () => { click('go'); press3(); click('go'); click('go'); press2(); },
    'another robot while the mode is on': () => { click('go'); choose('B'); press2(); },
    'the pose of the robot is chosen between press and release': () => { click('go'); const at = press2(false); [...body.querySelectorAll('button')].find((b) => b.innerText.trim() === 'srf-map.initial_pose.estimate').click(); at.up(); },
    'waypoints are switched off between press and release': () => { click('add_waypoints'); const at = press2(false); click('add_waypoints'); at.up(); },
    'another robot between press and release': () => { click('go'); const at = press2(false); choose('B'); at.up(); },
    'another robot after a goal was placed': () => { click('go'); press3(); choose('B'); click('go'); },
    'another robot while the tab is not shown': () => { click('go'); press3(); menu.disconnected(host, panel); choose('B'); menu.connected(host, panel); click('go'); },
    'another robot after waypoints': async () => { click('add_waypoints'); press2(); await wait(350); choose('B'); click('start'); },
    'waypoints go to the robot they were set for': async () => { click('add_waypoints'); press2(); await wait(350); click('start'); },
  };
  const got = {};
  for (const [name, step] of Object.entries(steps)) {
    choose('A');
    click('cancel_stop');
    await wait(650);  // 두 번 누르기로 보지 않게
    sent.length = 0;
    await step();
    await wait(20);
    got[name] = sent.map((one) => one.join(' '));
  }
  return got;
};
const files = { '/t.html': '<!doctype html><body>', '/srf_nav.js': nav, '/srf_map.js': map + '/artifacts/viz/web/srf_map.js' };
const server = createServer(async (request, response) => {
  const path = request.url.split('?')[0], html = path.endsWith('.html');
  const text = html ? files[path] : await readFile(files[path] ?? viz + '/artifacts/web' + path).catch(() => null);
  response.writeHead(text === null ? 404 : 200, { 'content-type': html ? 'text/html' : 'text/javascript' }).end(text);
}).listen(0, '127.0.0.1');
await new Promise((ok) => server.once('listening', ok));
const page = await open('http://127.0.0.1:' + server.address().port + '/t.html');
const got = await page.evaluate('(' + PAGE + ')()');
await page.close();
server.close();
const go = 'nav/navigate_to_pose A', stop = 'nav/cancel A';
assert.deepEqual(got, {
  'Enter on the stop button': [stop],
  'Enter with nothing focused sends the placed goal': [go],
  'stop, then a press on the map': [stop],
  'stop while the pose of the robot is chosen, then a press on the map': [stop],
  'Go twice on a placed goal, then a press on the map': [go],
  'another robot while the mode is on': [],
  'the pose of the robot is chosen between press and release': [],
  'waypoints are switched off between press and release': [],
  'another robot between press and release': [],
  'another robot after a goal was placed': [],
  'another robot while the tab is not shown': [],
  'another robot after waypoints': [],
  'waypoints go to the robot they were set for': ['nav/navigate_through_poses A'],
});
console.log('ok');
process.exit(0);
