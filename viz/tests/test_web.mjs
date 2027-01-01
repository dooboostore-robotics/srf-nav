// 웹 Navigation 패널 (artifacts/viz/web/srf_nav.js) 을 진짜 Chrome 에서, host 만 흉내 내어: 정지했거나 다른 로봇을 고른 뒤에 앞에 고르던 것이 로봇을 움직이지 않는다.
//   node test_web.mjs <srf-viz 폴더> <srf-map 폴더> [srf_nav.js]
import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const viz = resolve(process.argv[2]), map = resolve(process.argv[3]);
const nav = process.argv[4] ?? fileURLToPath(new URL('../../artifacts/viz/web/srf_nav.js', import.meta.url));
const { playPage } = await import(viz + '/tests/web/play_page.mjs');

// 브라우저 안에서 돈다. sent = 로봇에게 나간 것 [무엇, ★]
const PAGE = async () => {
  const sent = [], topics = {}, tools2 = [], tools3 = [], body = document.createElement('div');
  let star = 'A', early = '';  // early: the goal_status that comes before the answer of the cancel
  const poses = [];  // the goals that went out
  const callService = async (method, params) => {
    if (method === 'nav/list_plugins') return { loaded: [], available: [] };
    sent.push([method, star]);
    if (method === 'nav/cancel') for (const told of early ? topics.goal_status : []) told({ data: early }, star);
    if (method === 'nav/navigate_to_pose') poses.push(params);
    return { accepted: true, canceled: true };
  };
  const goals = [];  // {feedback, end}: of the goals that went out
  const sendGoal = async (action, goal, { feedback }) => { const answer = await callService(action, goal); return { ...answer, result: new Promise((ok, no) => goals.push({ feedback, end: (why, name = 'Error') => (why ? no(Object.assign(new Error(why), { name })) : ok({ message: '' })) })) }; };
  document.body.append(body);
  const references = told();
  const host = {
    window, references, targetChanges: told(), subscribe: (name, callback) => { (topics[name] ??= []).push(callback); }, addMapTool: (tool) => tools2.push(tool), add3dTool: (tool) => tools3.push(tool),
    callService, sendGoal, cancelGoalToTargets: async (method) => [{ origin: star, value: await callService(method) }], reference: () => star, targets: () => [star], appLabel: (origin) => origin,
    lookup: () => ({ z: 0 }), frameTransform: () => ({ x: 0, y: 0, yaw: 0 }), transformPoint: (_, x, y) => ({ x, y }), latest() {}, noteReferenceOnly() {}, toast() {}, addOverlay() {}, getParameters: async () => ({}),
    publish: (topic) => sent.push([topic, star]), Writer: class { f64() {} str() {} result() { return []; } },
  };
  const { menu, overlays } = (await import('/srf_nav.js')).default.navigation(host), { factory: panel } = menu;
  body.append(panel);
  menu.connected(host, panel);
  await wait(50);
  const button = (key) => [...body.querySelectorAll('button')].find((b) => b.innerText.trim() === 'srf-nav.navigation.' + key);  const click = (key) => button(key).click();
  const tool = (tools) => tools.find((one) => one.active());
  const press2 = (up = true) => { const at = tool(tools2); at?.down({ x: 1, y: 2 }); if (up) at?.up(); return at; };
  const press3 = () => { const at = { x: 0, y: 0, onPlane: () => ({ x: 3, y: 4 }) }, one = tool(tools3); one.down(at, {}); one.up(at); };
  const choose = (name) => { star = name; references.next(name); for (const told of topics.slam_status) told({ data: 'localization' }, name); };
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
  // The goal in the 3D view, seen from aslant: 1 m = 100 px, and 1 m up is 50 px up
  const context = document.createElement('canvas').getContext('2d'), project3d = (x, y, z) => ({ x: 100 * x, y: 100 * y - 50 * z });
  const at = (x, y) => ({ x, y, onPlane: (z) => ({ x: x / 100, y: (y + 50 * z) / 100 }), heightAt: () => 1 });
  const enter = () => document.body.dispatchEvent(new KeyboardEvent('keydown', { key: 'Enter', bubbles: true }));
  const grab = (event = {}) => { const one = tool(tools3); one.down(at(300, 375), event); one.move(at(400, 475)); return one; };  // its mark is drawn 0.5 m high, at (300, 375)
  const drags = {
    'nothing dragged': () => {},
    'turned with Ctrl': () => { grab({ ctrlKey: true }).up(at(400, 475)); },
    'moved': () => { grab().up(at(400, 475)); },
    'Enter and Go while it is dragged': () => { const one = grab(); enter(); click('go'); one.up(at(400, 475)); },
    ...Object.fromEntries(['', 'ctrlKey', 'shiftKey'].map((key) => ['cancelled ' + key, () => { grab({ [key]: true }).cancel(); }])),
    'sent, then dragged and cancelled': () => { enter(); grab().cancel(); },
    'placed and cancelled': () => { click('cancel_stop'); click('go'); const one = tool(tools3); one.down(at(300, 400), {}); one.move(at(400, 400)); one.cancel(); },
  };
  const placed = {};
  for (const [name, drag] of Object.entries(drags)) {
    click('cancel_stop');
    await wait(650);
    poses.length = 0;
    click('go');
    press3();
    for (const { order3d, draw3d } of overlays) if (order3d === 50 || order3d === 70) draw3d(context, { project3d });
    drag();
    const early = poses.length;
    enter();
    await wait(20);
    placed[name] = [early, ...poses.map(({ x, y, z, yaw }) => [x, y, z, yaw].map((value) => Math.round(value * 1000) / 1000).join(' '))];
  }
  const said = [];
  for (early of ['', 'canceled']) {
    click('cancel_stop');
    await wait(20);
    said.push(['srf-nav.navigation.cancel_requested', 'canceled'].filter((text) => body.innerText.split('\n').some((line) => line.trim() === text)));
  }
  // how far it is, and why it failed: of the last goal only, and not after a stop or for another robot
  const news = [], look = (name) => news.push([name, body.querySelector('.left').hidden ? '' : body.querySelector('.left').textContent, body.querySelector('.goal').textContent]);
  const drive = async () => { choose('A'); await wait(650); click('go'); press2(); await wait(20); return goals.at(-1); };
  let goal = await drive();
  goal.feedback({ distance_remaining: 3.21 });
  look('on its way');
  goal.end('the goal is in a wall');
  await wait(20);
  look('failed');
  const old = await drive();
  goal = await drive();
  old.feedback({ distance_remaining: 9 });
  old.end('replaced');
  await wait(20);
  look('the one before is no news');
  goal.feedback({ distance_remaining: 1 });
  goal.end();
  await wait(20);
  look('there');
  goal = await drive();
  goal.feedback({ distance_remaining: 1 });
  goal.end('websocket closed', 'Disconnected');  // it has not failed: the robot goes on
  await wait(20);
  look('the connection was lost');
  for (const [name, leave] of [['stopped', () => click('cancel_stop')], ['another robot', () => choose('B')]]) {
    goal = await drive();
    goal.feedback({ distance_remaining: 2 });
    leave();
    await wait(20);
    goal.feedback({ distance_remaining: 1.5 });
    goal.end('late');
    await wait(20);
    look(name);
  }
  // the SLAM tab: the map by itself. An App without that part never says explore_status
  const asked = [], alone = [], slam = (await import('/srf_nav.js')).default.slam({ ...host,
    callServiceToTargets: async (method, params) => { asked.push([method, params.mode ?? ''].join(' ').trim()); return [{ origin: 'A', value: { ok: true } }]; },
    cancelGoalToTargets: async (method) => { asked.push(method); return [{ origin: 'A', value: {} }]; } }).menu.factory;
  body.append(slam);
  await wait(50);
  const tell = (topic, data) => { for (const told of topics[topic]) told({ data }, star); }, alight = slam.querySelector('.explore-switch');
  const see = () => alone.push(alight.hidden ? 'hidden' : [alight.innerText.trim(), slam.querySelector('.explore').textContent].join(' | '));
  tell('slam_status', 'idle'), see();
  tell('explore_status', 'idle'), see(), alight.click(), await wait(20);
  tell('slam_status', 'mapping'), alight.click(), await wait(20);
  tell('explore_status', 'exploring frontiers=3'), see(), alight.click(), await wait(20);
  for (const end of ['complete', 'cancelled', 'no_map']) tell('explore_status', end), see();
  choose('B'), see();
  return { got, goals: placed, said, news, asked, alone };
};
const page = await playPage({ '/srf_nav.js': nav, '/srf_map.js': map + '/artifacts/viz/web/srf_map.js' });
const { got, goals, said, news, asked, alone } = await page.evaluate('(' + PAGE + ')()');
await page.close();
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
assert.deepEqual(goals, {
  'nothing dragged': [0, '3 4 0 0'],
  'turned with Ctrl': [0, '3 4 0 0.785'],  // on the plane where it is drawn
  'moved': [0, '4 5 0 0'],
  'Enter and Go while it is dragged': [0, '4 5 0 0'],
  'cancelled ': [0, '3 4 0 0'],
  'cancelled ctrlKey': [0, '3 4 0 0'],
  'cancelled shiftKey': [0, '3 4 0 0'],
  'sent, then dragged and cancelled': [1, '3 4 0 0'],
  'placed and cancelled': [0],
});
assert.deepEqual(said, [['srf-nav.navigation.cancel_requested'], ['canceled']]);  // the answer does not cover what goal_status said
assert.deepEqual(news, [
  ['on its way', 'srf-nav.navigation.left_to_the_goal', '-'],
  ['failed', '', 'navigation: the goal is in a wall'],
  ['the one before is no news', '', '-'],
  ['there', '', '-'],
  ['the connection was lost', '', 'srf-nav.navigation.connection_lost'],
  ['stopped', '', 'canceled'],
  ['another robot', '', '-'],
]);
assert.deepEqual(asked, ['map/slam_mode mapping', 'nav/explore', 'nav/explore', 'nav/explore_cancel']);  // SLAM is switched on only when it is off
assert.deepEqual(alone, ['hidden', 'srf-nav.slam.explore_start | -', 'srf-nav.slam.explore_stop | srf-nav.slam.exploring_left',
  ...['complete', 'cancelled', 'no_map'].map((end) => `srf-nav.slam.explore_start | srf-nav.slam.explore_${end}`), 'hidden']);
console.log('ok');
