import { tr } from '../i18n.js';
import { button, buttonRow, row, setLevel, numberDialog } from './util.js';

// ---- 지도 표시 · 지도 도구 (srf-viz 코어에서 옮겨 왔다) ----
// costmap (global · local) · plan · local_plan, 보낸 목표 · 웨이포인트, 지도 누르기 도구 (목표 · Initialpose Estimate · 웨이포인트)
const PLAN_COLOR = '#ff3d00';  // 진한 주황빨강 — odom 분홍 · costmap 자홍 · 지도 파랑과 겹치지 않게
const COSTMAP_LEGEND = 'linear-gradient(90deg, rgb(0,0,255), rgb(255,0,0) 70%, rgb(0,255,255) 70%, rgb(0,255,255) 85%, rgb(255,0,255) 85%)';  // 낮음→높음 · 몸 안 · 벽
// 목표 상태: 패널이 mode 를 고르고, 지도 도구가 waypoints · lastGoal 을 채운다
const nav = {
  mode: '',          // '', 'pose', 'preview', 'move', 'waypoint'
  lastGoal: null,    // {x, y, yaw, preview, z} — z 는 3D 탭에서 찍은 목표만 (없거나 0 = 지금 높이 그대로)
  waypoints: [],     // [{x, y, yaw}]
  onSent: () => {},  // 목표 · 위치를 보냈다 (패널이 모드를 끈다)
};
let goalDrag = null;  // 3D 탭에서 끌고 있는 목표 {x, y, z, preview, height: 높이만 바꾸는 중 (Shift)}
let waypointDraft = null;  // 누른 지점 + 끌고 있는 지점 {x, y, cx, cy}
// ---- srf-viz 코어 app.js 에서 옮긴 그리기 함수가 그대로 돌게, 코어의 전역 이름을 host 로 잇는다 ----
let host = null;
let context = null, context3d = null, view = null, worldToScreen = null, project3d = null;
const frameTransform = (...args) => host.frameTransform(...args);
const transformPoint = (...args) => host.transformPoint(...args);
function bindHost(viewerHost) {
  host = viewerHost;
}
const in2d = (draw) => (ctx, info) => {
  context = ctx;
  worldToScreen = info.worldToScreen;
  view = info.view;
  draw();
};
const in3d = (draw) => (ctx, info) => {
  context3d = ctx;
  project3d = info.project3d;
  draw();
};

// 높이 층 costmap (<name>/costmap_voxels — 드론) 을 3D 탭에 부피로: 장애물은 불투명한 껍질 (위가 뚫린 면은 밝게, 옆면은 높이에 따라 어둡게 → 모양이 읽힌다),
// 팽창은 그 둘레의 안개 — 비용이 낮을수록 (바깥) 옅고, 점이 칸보다 커서 겹치므로 20 cm 층 경계가 안 보인다. 받은 장마다 한 번 푼다.
//   점의 16 번째 바이트 = 종류 (costmap_node 의 voxel_cloud): 비용 1 ~ 253 · 장애물 254 · 위가 뚫린 장애물 255.
// WebGL (info.drawPoints) 이 없으면 CPU 로: 점마다 투영해 같은 색끼리 한 번에 칠한다 (느리고 껍질 · 안개 없이 색 점)
// shortcut: 높이 자르기 · 투명도 조절은 없다 (플러그인에 슬라이더를 다는 길이 없다) — 속이 안 보여 답답하면 코어에 설정 칸을 낸다
function drawVoxels3d(name, info) {
  const cloud = host.latest(name);
  const resolution = host.latest(name.replace('_voxels', ''))?.resolution;  // 바닥 칸 크기 — 같이 오는 2D costmap 에서
  if (!cloud || !cloud.fields || !resolution) return;
  if (cloud._voxels === undefined) {
    cloud._voxels = null;
    const field = (key) => cloud.fields.find((f) => f.name === key);
    const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
    const count = cloud.width * cloud.height, step = cloud.point_step;
    if (fx && fy && fz && frgb && step && cloud.data.length >= count * step) {
      const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
      const kindOf = (rgb) => Math.max(1, rgb >>> 24);
      let solid = 0, low = Infinity, high = -Infinity;
      const heights = new Set();
      for (let i = 0; i < count; ++i) {
        const z = view.getFloat32(i * step + fz.offset, true);
        if (kindOf(view.getUint32(i * step + frgb.offset, true)) >= 254) ++solid;
        low = Math.min(low, z), high = Math.max(high, z), heights.add(Math.round(z * 1000));
      }
      const levels = [...heights].sort((a, b) => a - b);
      let layer = Infinity;
      for (let i = 1; i < levels.length; ++i) layer = Math.min(layer, (levels[i] - levels[i - 1]) / 1000);
      if (!Number.isFinite(layer)) layer = 0.2;
      // 층 (20 cm) 이 바닥 칸보다 두꺼우면 층 하나를 위아래 여러 점으로 나눈다 → 점이 정육면체처럼 고르게 놓여 층 줄무늬가 없다
      const parts = Math.max(1, Math.min(4, Math.round(layer / resolution)));
      solid *= parts;
      const xyz = new Float32Array(count * parts * 3), color = new Uint8Array(count * parts * 4);
      let shell = 0, haze = solid;  // 껍질 먼저, 안개는 그 뒤 (drawPoints 의 solid)
      for (let i = 0; i < count; ++i) for (let part = 0; part < parts; ++part) {
        const at = i * step, rgb = view.getUint32(at + frgb.offset, true);
        let kind = kindOf(rgb);
        if (kind === 255 && part < parts - 1) kind = 254;  // 지붕은 맨 위 조각만
        const o = kind >= 254 ? shell++ : haze++, z = view.getFloat32(at + fz.offset, true) + ((part + 0.5) / parts - 0.5) * layer;
        xyz[o * 3] = view.getFloat32(at + fx.offset, true);
        xyz[o * 3 + 1] = view.getFloat32(at + fy.offset, true);
        xyz[o * 3 + 2] = z;
        if (kind >= 254) {  // 껍질: 자홍, 지붕은 밝게 · 벽은 아래로 갈수록 어둡게
          const light = kind === 255 ? 1 : 0.45 + 0.35 * (high > low ? (z - low) / (high - low) : 1);
          color[o * 4] = 255 * light, color[o * 4 + 1] = 70 * light, color[o * 4 + 2] = 225 * light, color[o * 4 + 3] = 255;
        } else {            // 안개: 몸이 닿는 곳 (253) 은 청록, 그 밖은 주황 → 바깥으로 옅게
          const t = kind / 253;
          color[o * 4] = kind === 253 ? 0 : 255, color[o * 4 + 1] = kind === 253 ? 230 : 120 + 100 * t, color[o * 4 + 2] = kind === 253 ? 255 : 40;
          color[o * 4 + 3] = kind === 253 ? 12 : 3 + 20 * t * t;  // 여러 겹이 쌓여 짙어진다 — 한 점은 아주 옅게 (껍질이 비쳐 보여야 한다)
        }
      }
      cloud._voxels = { xyz, color, count: count * parts, solid, cell: layer / parts };
    }
  }
  const frame = host.frameTransform(cloud.header.frame);
  if (!cloud._voxels || !frame) return;
  const { xyz, color, count, solid } = cloud._voxels;
  const cell = Math.max(cloud._voxels.cell, resolution);  // 점 사이 간격 (m)
  const px = Math.min(info.width, info.height) * 0.95 * cell;  // 깊이 1 에서 칸 한 변의 화면 크기 (코어의 투영과 같다)
  if (info.drawPoints?.({ key: name, xyz, color, channels: 4, count, solid, frame, size: [px * 1.6, 2, 160] })) return;
  const c = Math.cos(frame.yaw), s = Math.sin(frame.yaw), paths = new Map();
  for (let i = 0; i < count; ++i) {
    const at = project3d(frame.x + c * xyz[i * 3] - s * xyz[i * 3 + 1], frame.y + s * xyz[i * 3] + c * xyz[i * 3 + 1], xyz[i * 3 + 2]);
    if (!at) continue;
    const key = ((color[i * 4] >> 4) << 8) | ((color[i * 4 + 1] >> 4) << 4) | (color[i * 4 + 2] >> 4);
    let path = paths.get(key);
    if (!path) paths.set(key, (path = new Path2D()));
    path.rect(at.x - 1.5, at.y - 1.5, 3, 3);
  }
  for (const [key, path] of paths) {
    context3d.fillStyle = '#' + key.toString(16).padStart(3, '0');
    context3d.fill(path);
  }
}

function costmapCanvas(grid) {
  if (grid._costCanvas) return grid._costCanvas;
  if (!grid.width || !grid.height) return null;
  const image = document.createElement('canvas');
  image.width = grid.width;
  image.height = grid.height;
  const imageContext = image.getContext('2d');
  const imageData = imageContext.createImageData(grid.width, grid.height);
  const pixels = imageData.data;
  // Qt Viz의 costmap_color()와 같은 팔레트:
  //   -1 unknown(회청록) / 0 free(투명) / 1..98 blue→red / 99 inscribed(cyan) / 100 lethal(magenta)
  for (let index = 0; index < grid.data.length; ++index) {
    const value = grid.data[index];
    const offset = index * 4;
    let r = 0, g = 0, b = 0, a = 0;
    if (value < 0) {
      r = 90; g = 120; b = 120; a = 80;
    } else if (value === 0) {
      a = 0;
    } else if (value >= 100) {
      r = 255; b = 255; a = 225;
    } else if (value === 99) {
      g = 255; b = 255; a = 220;
    } else {
      const t = value / 99;
      r = Math.round(255 * t);
      b = Math.round(255 * (1 - t));
      a = 190;
    }
    pixels[offset] = r; pixels[offset + 1] = g; pixels[offset + 2] = b; pixels[offset + 3] = a;
  }
  imageContext.putImageData(imageData, 0, 0);
  grid._costCanvas = image;
  return image;
}

// 3D: 경로를 그 높이 (pose z — 드론) 에 그린다
function draw3dPath(message, color, width) {
  if (!message || message.poses.length === 0) return;
  const transform = frameTransform(message.header.frame);
  if (!transform) return;
  context3d.beginPath();
  let started = false;
  for (const pose of message.poses) {
    const point = transformPoint(transform, pose.pose.position.x, pose.pose.position.y);
    const screen = project3d(point.x, point.y, (transform.z || 0) + (pose.pose.position.z || 0));
    if (!screen) { started = false; continue; }
    if (!started) { context3d.moveTo(screen.x, screen.y); started = true; }
    else context3d.lineTo(screen.x, screen.y);
  }
  context3d.strokeStyle = color;
  context3d.lineWidth = width;
  context3d.stroke();
}

function drawPath(message, color, width, marks = false) {
  if (!message || message.poses.length === 0) return;
  const transform = frameTransform(message.header.frame);
  if (!transform) return;
  context.beginPath();
  let started = false;
  for (const pose of message.poses) {
    const point = transformPoint(transform, pose.pose.position.x, pose.pose.position.y);
    const screen = worldToScreen(point.x, point.y);
    if (!started) { context.moveTo(screen.x, screen.y); started = true; }
    else context.lineTo(screen.x, screen.y);
  }
  context.strokeStyle = color;
  context.lineWidth = width;
  context.stroke();
  if (!marks) return;
  // 어디서 어디로: 시작 = 초록 점, 목적지 = 빨간 고리, 길을 따라 화면 40 px 마다 진행 방향 화살표
  const screens = message.poses.map((pose) => {
    const point = transformPoint(transform, pose.pose.position.x, pose.pose.position.y);
    return worldToScreen(point.x, point.y);
  });
  context.fillStyle = color;
  let travelled = 0;
  for (let i = 1; i < screens.length; ++i) {
    const dx = screens[i].x - screens[i - 1].x, dy = screens[i].y - screens[i - 1].y;
    travelled += Math.hypot(dx, dy);
    if (travelled < 40 || Math.hypot(dx, dy) < 0.5) continue;
    travelled = 0;
    const angle = Math.atan2(dy, dx);
    context.beginPath();
    context.moveTo(screens[i].x + 7 * Math.cos(angle), screens[i].y + 7 * Math.sin(angle));
    context.lineTo(screens[i].x + 6 * Math.cos(angle + 2.5), screens[i].y + 6 * Math.sin(angle + 2.5));
    context.lineTo(screens[i].x + 6 * Math.cos(angle - 2.5), screens[i].y + 6 * Math.sin(angle - 2.5));
    context.closePath();
    context.fill();
  }
  const first = screens[0], last = screens[screens.length - 1];
  context.fillStyle = '#2ecc71';
  context.beginPath();
  context.arc(first.x, first.y, 5, 0, Math.PI * 2);
  context.fill();
  context.strokeStyle = '#ff3b30';
  context.lineWidth = 2.5;
  context.beginPath();
  context.arc(last.x, last.y, 7, 0, Math.PI * 2);
  context.stroke();
}

function drawWaypointArrow(screen, yaw, color) {
  const length = Math.max(0.45 * view.scale, 18);
  const tip = { x: screen.x + Math.cos(yaw) * length, y: screen.y - Math.sin(yaw) * length };
  context.strokeStyle = color;
  context.lineWidth = 2;
  context.beginPath();
  context.moveTo(screen.x, screen.y);
  context.lineTo(tip.x, tip.y);
  context.stroke();
  const angle = Math.atan2(tip.y - screen.y, tip.x - screen.x);
  context.beginPath();
  context.moveTo(tip.x, tip.y);
  context.lineTo(tip.x - Math.cos(angle - 0.45) * 8, tip.y - Math.sin(angle - 0.45) * 8);
  context.lineTo(tip.x - Math.cos(angle + 0.45) * 8, tip.y - Math.sin(angle + 0.45) * 8);
  context.closePath();
  context.fillStyle = color;
  context.fill();
}

function drawWaypoints2d() {
  if (nav.waypoints.length === 0 && !waypointDraft) return;
  const screens = nav.waypoints.map((point) => worldToScreen(point.x, point.y));
  context.strokeStyle = 'rgba(255, 179, 107, 0.9)';
  context.lineWidth = 1.5;
  context.setLineDash([5, 4]);
  context.beginPath();
  screens.forEach((screen, index) => {
    if (index === 0) context.moveTo(screen.x, screen.y);
    else context.lineTo(screen.x, screen.y);
  });
  context.stroke();
  context.setLineDash([]);
  context.font = '11px system-ui';
  screens.forEach((screen, index) => {
    const point = nav.waypoints[index];
    drawWaypointArrow(screen, point.yaw || 0, 'rgba(255, 179, 107, 0.95)');
    context.fillStyle = index === screens.length - 1 ? '#ffb36b' : 'rgba(255, 179, 107, 0.75)';
    context.beginPath();
    context.arc(screen.x, screen.y, 7, 0, Math.PI * 2);
    context.fill();
    context.fillStyle = '#1b2230';
    context.fillText(String(index + 1), screen.x - (index + 1 >= 10 ? 6 : 3), screen.y + 4);
  });
  if (waypointDraft) {
    const start = worldToScreen(waypointDraft.x, waypointDraft.y);
    const dx = waypointDraft.cx - waypointDraft.x;
    const dy = waypointDraft.cy - waypointDraft.y;
    const yaw = (dx * dx + dy * dy > 1e-4) ? Math.atan2(dy, dx) : 0;
    drawWaypointArrow(start, yaw, 'rgba(120, 200, 255, 0.95)');
    context.strokeStyle = 'rgba(120, 200, 255, 0.9)';
    context.lineWidth = 1.5;
    context.beginPath();
    context.arc(start.x, start.y, 7, 0, Math.PI * 2);
    context.stroke();
  }
}

// Map 뷰에서도 3D와 같은 URDF 형상을 위에서 본 footprint/링크로 그린다.
// 기존에는 초록 화살표만 있어서 Qt Viz의 로봇 모델과 달라 보였다.

function drawGoal() {
  const goal = nav.lastGoal;
  if (!goal) return;
  const transform = frameTransform('map');
  if (!transform) return;
  const point = transformPoint(transform, goal.x, goal.y);
  const screen = worldToScreen(point.x, point.y);
  context.strokeStyle = goal.preview ? '#ffb36b' : '#54d18c';
  context.lineWidth = 2;
  context.beginPath();
  context.moveTo(screen.x - 7, screen.y); context.lineTo(screen.x + 7, screen.y);
  context.moveTo(screen.x, screen.y - 7); context.lineTo(screen.x, screen.y + 7);
  context.stroke();
  // 도착 방향: 22 px 화살표 (지도를 돌려 봐도 맞게 화면 좌표의 두 점으로 잰다)
  const yaw = transform.yaw + (goal.yaw || 0);
  const ahead = transformPoint(transform, goal.x, goal.y);
  const far = worldToScreen(ahead.x + Math.cos(yaw), ahead.y + Math.sin(yaw));
  const angle = Math.atan2(far.y - screen.y, far.x - screen.x);
  const tipX = screen.x + 22 * Math.cos(angle), tipY = screen.y + 22 * Math.sin(angle);
  context.fillStyle = context.strokeStyle;
  context.beginPath();
  context.moveTo(screen.x, screen.y); context.lineTo(tipX, tipY);
  context.stroke();
  context.beginPath();
  context.moveTo(tipX, tipY);
  context.lineTo(tipX - 8 * Math.cos(angle - 0.45), tipY - 8 * Math.sin(angle - 0.45));
  context.lineTo(tipX - 8 * Math.cos(angle + 0.45), tipY - 8 * Math.sin(angle + 0.45));
  context.closePath();
  context.fill();
}

function draw3dWaypoints() {
  if (waypointDraft) {  // 끄는 중: 누른 곳 → 끄는 곳 방향 화살표 (바닥 평면)
    const from = project3d(waypointDraft.x, waypointDraft.y, 0.05);
    const to = project3d(waypointDraft.cx, waypointDraft.cy, 0.05);
    if (from && to) {
      const color = nav.mode === 'pose' ? '#ff5fa2' : '#ffb36b';
      const angle = Math.atan2(to.y - from.y, to.x - from.x);
      context3d.strokeStyle = color;
      context3d.fillStyle = color;
      context3d.lineWidth = 2;
      context3d.beginPath();
      context3d.moveTo(from.x, from.y);
      context3d.lineTo(to.x, to.y);
      context3d.stroke();
      if (Math.hypot(to.x - from.x, to.y - from.y) > 6) {
        context3d.beginPath();
        context3d.moveTo(to.x, to.y);
        context3d.lineTo(to.x - 10 * Math.cos(angle - 0.4), to.y - 10 * Math.sin(angle - 0.4));
        context3d.lineTo(to.x - 10 * Math.cos(angle + 0.4), to.y - 10 * Math.sin(angle + 0.4));
        context3d.closePath();
        context3d.fill();
      }
      context3d.beginPath();
      context3d.arc(from.x, from.y, 5, 0, Math.PI * 2);
      context3d.fill();
    }
  }
  if (nav.waypoints.length === 0) return;
  context3d.font = '11px system-ui';
  nav.waypoints.forEach((waypoint, index) => {
    const point = project3d(waypoint.x, waypoint.y, 0.05);
    if (!point) return;
    const tip = project3d(waypoint.x + Math.cos(waypoint.yaw || 0) * 0.45,
                          waypoint.y + Math.sin(waypoint.yaw || 0) * 0.45, 0.05);
    if (tip) {
      context3d.strokeStyle = 'rgba(255, 179, 107, 0.9)';
      context3d.lineWidth = 1.5;
      context3d.beginPath();
      context3d.moveTo(point.x, point.y);
      context3d.lineTo(tip.x, tip.y);
      context3d.stroke();
    }
    context3d.fillStyle = 'rgba(255, 179, 107, 0.9)';
    context3d.beginPath();
    context3d.arc(point.x, point.y, index === nav.waypoints.length - 1 ? 5 : 3.5, 0, Math.PI * 2);
    context3d.fill();
    context3d.fillStyle = '#1b2230';
    context3d.fillText(String(index + 1), point.x - 3, point.y + 4);
  });
}

function draw3dGoal() {
  const goal = nav.lastGoal;
  if (!goal) return;
  const transform = frameTransform('map');
  if (!transform) return;
  const x = transform.x + Math.cos(transform.yaw) * goal.x -
            Math.sin(transform.yaw) * goal.y;
  const y = transform.y + Math.sin(transform.yaw) * goal.x +
            Math.cos(transform.yaw) * goal.y;
  const bottom = project3d(x, y, 0);
  const top = project3d(x, y, goal.z || 0.5);  // 높이 있는 목표 (3D 탭) 는 그 높이에 점, 바닥까지 기둥
  if (bottom && top) {
    const color = goal.draft ? '#ffb36b' : '#54d18c';  // 아직 안 보낸 목표는 주황
    if (goal.z || goal.draft) { context3d.fillStyle = '#c9d4e3'; context3d.font = '11px system-ui'; context3d.fillText(`${(goal.z || 0).toFixed(2)} m${goal.draft ? ` · ${tr('srf-nav.navigation.go_sends_it')}` : ''}`, top.x + 8, top.y + 4); }
    context3d.strokeStyle = color;
    context3d.lineWidth = 2;
    context3d.beginPath();
    context3d.moveTo(bottom.x, bottom.y);
    context3d.lineTo(top.x, top.y);
    context3d.stroke();
    context3d.fillStyle = color;
    context3d.beginPath();
    context3d.arc(top.x, top.y, goal.draft ? 6 : 4, 0, Math.PI * 2);
    context3d.fill();
    const z = goal.z || 0.5, yaw = transform.yaw + (goal.yaw || 0);
    const tip = project3d(x + Math.cos(yaw) * 0.6, y + Math.sin(yaw) * 0.6, z);  // 방향: 그 높이에서 0.6 m 화살표
    if (tip) {
      const angle = Math.atan2(tip.y - top.y, tip.x - top.x);
      context3d.beginPath();
      context3d.moveTo(top.x, top.y);
      context3d.lineTo(tip.x, tip.y);
      context3d.stroke();
      context3d.beginPath();
      context3d.moveTo(tip.x, tip.y);
      context3d.lineTo(tip.x - 9 * Math.cos(angle - 0.45), tip.y - 9 * Math.sin(angle - 0.45));
      context3d.lineTo(tip.x - 9 * Math.cos(angle + 0.45), tip.y - 9 * Math.sin(angle + 0.45));
      context3d.closePath();
      context3d.fill();
    }
  }
}

function sendGoal(x, y, yaw = 0, preview = false, z = 0) {
  nav.lastGoal = { x, y, yaw, preview, z };
  host.noteReferenceOnly(preview ? tr('srf-nav.navigation.preview_path') : tr('srf-nav.navigation.goal'));
  return host.rpc(preview ? 'nav/compute_path_to_pose' : 'nav/navigate_to_pose', { x, y, yaw, z })
    .then((response) => {
      if (!response.accepted) throw new Error(response.error || tr('srf-nav.navigation.goal_rejected'));
      return response;
    })
    .catch((error) => {
      host.toast(`navigation: ${error.message}`);
      return null;
    });
}

// geometry_msgs/PoseWithCovarianceStamped (kind 13) → initialpose
function sendInitialPose(x, y, yaw = 0) {
  const writer = new host.Writer();
  writer.f64(Date.now() / 1000);
  writer.str('map');
  writer.f64(x); writer.f64(y); writer.f64(0);
  writer.f64(0); writer.f64(0); writer.f64(Math.sin(yaw / 2)); writer.f64(Math.cos(yaw / 2));
  for (let index = 0; index < 36; ++index) {
    writer.f64(index === 0 ? 0.25 : index === 7 ? 0.25 : index === 35 ? 0.0685 : 0.0);
  }
  host.noteReferenceOnly('initialpose');
  return host.sendBinary('initialpose', 13, writer.data);
}

// 3D 탭에서 놓아 둔 목표 (draft) 를 보낸다
// preview 면 경로만 보고 목표는 놓인 채 남는다 (이어서 [이동] 으로 보낸다)
nav.sendDraft = (preview = nav.lastGoal?.preview) => {
  const goal = nav.lastGoal;
  if (!goal?.draft) return;
  sendGoal(goal.x, goal.y, goal.yaw || 0, preview, goal.z);
  if (preview) nav.lastGoal = { ...goal, preview, draft: true };
  if (nav.mode) nav.onSent();
};
nav.sendWaypoints = (preview) => {
  host.noteReferenceOnly(tr('srf-nav.navigation.waypoints_3'));
  return host.rpc(preview ? 'nav/compute_path_through_poses' : 'nav/navigate_through_poses', {
    poses: nav.waypoints.map(({ x, y, yaw }) => ({ x, y, yaw })),
  }).then((response) => {
    if (!response.accepted) throw new Error(response.error || tr('srf-nav.navigation.goal_rejected'));
    return response;
  });
};
// 취소 · 정지는 대상 모두에게 — 로봇마다 그 로봇의 이동 목표를 모두 (다른 패널 · App 이 보낸 것까지)
nav.cancel = () => host.rpcTargets('nav/cancel').then((replies) => {
  const failed = replies.filter((reply) => reply.error);
  if (failed.length) host.toast(tr('srf-nav.navigation.cancel_failed', failed.map((reply) => `${host.appLabel(reply.origin) || tr('srf-nav.common.robot')} ${reply.error.message}`).join(' · ')));
  return { ok: !failed.length, canceled: replies.some((reply) => reply.value?.canceled) };
});

function addNavigationDisplays(viewerHost) {
  bindHost(viewerHost);
  // 지도 누르기: 누른 곳 = 위치, 끌면 방향
  const mapTool = {
    active: () => nav.mode !== '',
    down(world) { waypointDraft = { x: world.x, y: world.y, cx: world.x, cy: world.y }; },
    move(world) { if (waypointDraft) { waypointDraft.cx = world.x; waypointDraft.cy = world.y; } },
    cancel() { waypointDraft = null; },
    up() {
      const draft = waypointDraft;
      waypointDraft = null;
      if (!draft) return;
      const dx = draft.cx - draft.x;
      const dy = draft.cy - draft.y;
      const yaw = (dx * dx + dy * dy > 1e-4) ? Math.atan2(dy, dx) : 0;
      if (nav.mode === 'waypoint') {
        nav.waypoints.push({ x: draft.x, y: draft.y, yaw });
      } else if (nav.mode === 'pose') {
        sendInitialPose(draft.x, draft.y, yaw);
        nav.onSent();
      } else {
        sendGoal(draft.x, draft.y, yaw, nav.mode === 'preview');
        nav.onSent();
      }
    },
  };
  host.addMapTool(mapTool);
  // 3D 탭: 미리보기 · 이동 모드에서 누른 곳 = 로봇의 지금 높이 평면 위의 목표. 찍힌 표식은 (모드가 꺼진 뒤에도) 끌어 옮긴다 — Shift+끌기는 높이만 · Ctrl+끌기는 방향만. 처음 누른 채 끌면 방향. [이동] · [경로 미리보기] 를 한 번 더 누르거나 Enter 로 보낸다
  // Initialpose Estimate · 웨이포인트는 3D 탭에서도 2D 탭과 같다 (누른 곳 = 바닥 평면 위의 자리, 끌면 방향) — 높이는 안 쓴다 (2D 위치 추정)
  const flat = (pointer) => pointer.onPlane(0);  // 바닥에 깔린 2D 지도를 보고 찍는다
  let flatDrag = false;
  host.add3dTool?.({
    active: () => nav.mode !== '' || nav.lastGoal !== null,
    down(pointer, event) {
      if (nav.mode === 'pose' || nav.mode === 'waypoint') {
        const at = flat(pointer);
        if (!at) return false;
        flatDrag = true;
        mapTool.down(at);
        return true;
      }
      const goal = nav.lastGoal;
      const mark = goal && project3d ? project3d(goal.x, goal.y, goal.z || 0.5) : null;
      if (mark && Math.hypot(mark.x - pointer.x, mark.y - pointer.y) < 14) {  // 표식을 잡았다: 옮기기 · Shift 높이 · Ctrl 방향
        goalDrag = { x: goal.x, y: goal.y, z: goal.z || 0, yaw: goal.yaw || 0, preview: goal.preview, kind: event.shiftKey ? 'z' : event.ctrlKey ? 'yaw' : 'xy' };
      } else if ((nav.mode === 'preview' || nav.mode === 'move') && !goal?.draft) {  // 놓아 둔 목표가 있으면 표식만 잡힌다 (다른 곳은 화면 돌리기)
        const z = host.lookup('map', 'base_link')?.z || 0;
        const at = pointer.onPlane(z);
        if (!at) return false;
        goalDrag = { x: at.x, y: at.y, z, yaw: 0, preview: nav.mode === 'preview', kind: 'yaw' };  // 누른 곳 = 자리, 끌면 방향 (2D 탭과 같다)
      } else {
        return false;
      }
      nav.lastGoal = { ...goalDrag, draft: true };
      return true;
    },
    move(pointer) {
      if (flatDrag) { const at = flat(pointer); if (at) mapTool.move(at); return; }
      if (!goalDrag) return;
      if (goalDrag.kind === 'z') {
        const z = pointer.heightAt(goalDrag.x, goalDrag.y);
        if (z !== null) goalDrag.z = Math.max(0, Math.min(10, z));
      } else {
        const at = pointer.onPlane(goalDrag.z);
        if (at && goalDrag.kind === 'xy') { goalDrag.x = at.x; goalDrag.y = at.y; }
        else if (at && Math.hypot(at.x - goalDrag.x, at.y - goalDrag.y) > 0.05) goalDrag.yaw = Math.atan2(at.y - goalDrag.y, at.x - goalDrag.x);
      }
      nav.lastGoal = { ...goalDrag, draft: true };
    },
    cancel() { goalDrag = null; flatDrag = false; mapTool.cancel(); },
    up() {
      if (flatDrag) { flatDrag = false; mapTool.up(); return; }
      goalDrag = null;  // 놓아도 보내지 않는다: 자리 · 높이 · 방향을 맞춘 뒤 [이동] · [경로 미리보기] 를 한 번 더 누르거나 Enter 로 보낸다 (nav.lastGoal.draft)
    },
  });
  window.addEventListener('keydown', (event) => {  // 웨이포인트 모드: Backspace = 마지막 취소
    if (event.target instanceof HTMLInputElement || event.target instanceof HTMLSelectElement ||
        event.target instanceof HTMLTextAreaElement) return;
    if (event.key === 'Enter' && nav.lastGoal?.draft) { event.preventDefault(); nav.sendDraft(); return; }
    if (event.key === 'Backspace' && nav.mode === 'waypoint' && nav.waypoints.length > 0) {
      event.preventDefault();
      nav.waypoints.pop();
    }
  });

  for (const name of ['global_costmap/costmap_voxels', 'local_costmap/costmap_voxels']) host.onTopic(name, () => {}, { kind: 21, qos: 'latched' });  // 로봇이 낼 때만 온다 (voxel_layer)
  host.addOverlay({
    key: 'global_costmap', topics: ['global_costmap/costmap', 'global_costmap/costmap_voxels'], label: tr('srf-nav.navigation.global_costmap'), color: COSTMAP_LEGEND, visible: false, order: 20,
    draw2d() { host.draw.grid2d('global_costmap/costmap', costmapCanvas, 0.55); },
    draw3d(ctx, info) { host.draw.grid3d('global_costmap/costmap', costmapCanvas, 0.6); drawVoxels3d('global_costmap/costmap_voxels', info); },
  });
  host.addOverlay({
    key: 'local_costmap', topics: ['local_costmap/costmap', 'local_costmap/costmap_voxels'], label: tr('srf-nav.navigation.local_costmap'), color: COSTMAP_LEGEND, visible: false, order: 21,
    draw2d() { host.draw.grid2d('local_costmap/costmap', costmapCanvas, 0.6); },
    draw3d(ctx, info) { host.draw.grid3d('local_costmap/costmap', costmapCanvas, 0.7); drawVoxels3d('local_costmap/costmap_voxels', info); },
  });
  // 밝은 지도 위에서도 보이게 굵게 (파랑은 지도 · 셀 선과 묻혔다)
  host.addOverlay({ key: 'path', topics: ['plan'], label: tr('srf-nav.navigation.plan'), color: PLAN_COLOR, order: 30, draw2d: in2d(() => drawPath(host.latest('plan'), PLAN_COLOR, 3, true)), draw3d: in3d(() => draw3dPath(host.latest('plan'), PLAN_COLOR, 3)) });
  host.addOverlay({ key: 'local_plan', topics: ['local_plan'], label: tr('srf-nav.navigation.local_plan'), color: '#54d18c', order: 31, draw2d: in2d(() => drawPath(host.latest('local_plan'), '#54d18c', 1.5)), draw3d: in3d(() => draw3dPath(host.latest('local_plan'), '#54d18c', 1.5)) });
  host.addOverlay({ order: 50, order3d: 50, draw2d: in2d(() => { drawGoal(); drawWaypoints2d(); }), draw3d: in3d(draw3dWaypoints) });
  host.addOverlay({ order3d: 70, draw3d: in3d(draw3dGoal) });
  // localization 인데 아직 map→odom 이 없다: 위에 안내
  host.addOverlay({
    order: 99,
    draw2d(ctx) {
      const slam = host.latest('slam_status');
      const mode = slam && typeof slam.data === 'string' ? slam.data : '';
      if (mode === 'localization' && !host.lookup('map', 'odom')) {
        ctx.fillStyle = 'rgba(255, 179, 107, 0.95)';
        ctx.font = '13px system-ui';
        ctx.fillText(tr('srf-nav.navigation.localizing_set_it_right_away'), 14, 24);
      }
    },
  });
}

export function init(host) {
  addNavigationDisplays(host);
  const body = host.addPanel(tr('srf-nav.common.navigation'), { route: 'targets', routeNote: tr('srf-nav.navigation.goals_initialpose_waypoints_only_to') });
  const status = row(body, tr('srf-nav.navigation.goal_2'));
  // 대상이 여럿이면 로봇마다 goal 상태 한 줄 — 위 칸은 기준 ★ 것
  const perTarget = document.createElement('div');
  perTarget.className = 'muted';
  perTarget.style.cssText = 'font-size:11px;white-space:pre;margin:2px 0 6px';
  body.append(perTarget);
  const goalOf = new Map();
  const renderPerTarget = () => {
    const targets = host.targets?.() ?? [];
    perTarget.hidden = targets.length < 2;
    perTarget.textContent = targets.map((origin) => `${origin === host.reference() ? '★' : '·'} ${host.appLabel(origin)}  ${goalOf.get(origin) || '-'}`).join('\n');
  };
  host.onTopic('goal_status', (message, origin) => { goalOf.set(origin, String(message.data || '-')); renderPerTarget(); }, { allOrigins: true });
  window.addEventListener('app-targets', renderPerTarget);
  // 지금 쓰는 경로 계획기 · 주행 제어기 (planner_server · controller_server 파라미터에서 읽는다)
  const plannerRow = row(body, 'planner');
  const controllerRow = row(body, 'controller');
  const hint = document.createElement('div');
  hint.className = 'muted';
  body.append(hint);

  let slamMode = 'idle';
  let mode = '';  // '', 'pose', 'preview', 'move', 'waypoint'

  // ---- 위치 ----
  const poseTitle = document.createElement('div');
  poseTitle.className = 'muted';
  poseTitle.textContent = tr('srf-nav.navigation.position_localization');
  body.append(poseTitle);
  const poseRow = buttonRow(body);
  const poseButton = button(poseRow, tr('srf-nav.navigation.initialpose_estimate'), () => toggle('pose'));
  const cancelButton = button(poseRow, tr('srf-nav.navigation.cancel_stop'), async () => {
    nav.waypoints = [];
    nav.lastGoal = null;  // 목표 표식 (놓아 둔 것 포함) 도 지운다
    const { ok, canceled } = await nav.cancel();
    setLevel(status, !ok ? tr('srf-nav.navigation.some_robots_did_not_get') : canceled ? tr('srf-nav.navigation.cancel_requested') : tr('srf-nav.navigation.there_is_no_goal_to'), ok ? 'warn' : 'bad');
  }, 'danger');

  // ---- 단일 목표 ----
  const singleTitle = document.createElement('div');
  singleTitle.className = 'muted';
  singleTitle.textContent = tr('srf-nav.navigation.one_goal_click_the_map');
  body.append(singleTitle);
  const singleRow = buttonRow(body);
  // 3D 탭에 놓아 둔 목표 (draft) 가 있으면 같은 버튼이 그것을 보낸다 (Enter 는 놓을 때 고른 쪽)
  const previewButton = button(singleRow, tr('srf-nav.navigation.preview_path'), () => (nav.lastGoal?.draft ? nav.sendDraft(true) : toggle('preview')));
  const moveButton = button(singleRow, tr('srf-nav.navigation.go'), () => (nav.lastGoal?.draft ? nav.sendDraft(false) : toggle('move')), 'primary');

  // ---- 멀티 목표 ----
  const multiTitle = document.createElement('div');
  multiTitle.className = 'muted';
  multiTitle.textContent = tr('srf-nav.navigation.several_goals_waypoints');
  body.append(multiTitle);
  const multiRow = buttonRow(body);
  const waypointButton = button(multiRow, tr('srf-nav.navigation.add_waypoints'), () => toggle('waypoint'));
  const multiPreview = button(multiRow, tr('srf-nav.navigation.preview_path'), () => sendMulti(true));
  const multiGo = button(multiRow, tr('srf-nav.navigation.start'), () => sendMulti(false), 'primary');
  const clearButton = button(multiRow, tr('srf-nav.navigation.clear'), async () => {
    nav.waypoints = [];
    await nav.cancel();
    setLevel(status, tr('srf-nav.navigation.waypoints_cleared'), 'warn');
    updateUi();
  });
  const countLabel = document.createElement('div');
  countLabel.className = 'muted';
  body.append(countLabel);

  function disarm() {
    nav.mode = '';
  }

  function toggle(next) {
    if (next === 'pose' && slamMode === 'idle') {
      setLevel(status, tr('srf-nav.navigation.load_a_map_first_localization'), 'bad');
      host.toast(tr('srf-nav.navigation.load_a_map_in_the'));
      mode = '';
      disarm();
      updateUi();
      return;
    }
    const same = mode === next;
    disarm();
    mode = same ? '' : next;
    nav.mode = mode;  // 지도 누르기 도구가 이 모드로 받는다
    updateUi();
  }

  async function sendMulti(preview) {
    const count = nav.waypoints.length;
    if (count === 0) {
      setLevel(status, tr('srf-nav.navigation.no_waypoints_click_the_map'), 'warn');
      return;
    }
    if (slamMode !== 'localization') {
      setLevel(status, tr('srf-nav.navigation.load_a_map_first_localization_2'), 'warn');
      return;
    }
    try {
      await nav.sendWaypoints(preview);
      setLevel(status, preview ? tr('srf-nav.navigation.preview_of_waypoints_the_robot_2', count) : tr('srf-nav.navigation.started_with_waypoints_3', count),
               preview ? 'warn' : 'ok');
    } catch (error) {
      setLevel(status, `navigation: ${error.message}`, 'bad');
    }
  }

  function updateUi() {
    poseButton.className = mode === 'pose' ? 'primary' : '';
    previewButton.className = mode === 'preview' ? 'primary' : '';
    moveButton.className = mode === 'move' ? 'primary' : '';
    waypointButton.className = mode === 'waypoint' ? 'primary' : '';
    const count = nav.waypoints.length;
    multiPreview.disabled = count === 0;
    multiGo.disabled = count === 0;
    clearButton.disabled = count === 0;

    if (mode === 'pose') {
      hint.textContent = tr('srf-nav.navigation.press_and_drag_on_the');
    } else if (mode === 'preview') {
      hint.textContent = `${tr('srf-nav.navigation.click_the_map_only_plans')} · ${tr('srf-nav.navigation.3d_view_press_and_drag')}`;
    } else if (mode === 'move') {
      hint.textContent = `${tr('srf-nav.navigation.click_the_map_goes_to')} · ${tr('srf-nav.navigation.3d_view_press_and_drag')}`;
    } else if (mode === 'waypoint') {
      hint.textContent = tr('srf-nav.navigation.click_the_map_adds_a');
    } else {
      hint.textContent = tr('srf-nav.navigation.choose_a_mode_position_one');
    }
    countLabel.textContent = tr('srf-nav.navigation.waypoints_4', count) +
      (slamMode === 'localization' ? '' : ` · SLAM: ${slamMode}`);
  }

  nav.onSent = () => {  // 목표 · 위치는 한 번 보내면 모드를 끈다 (웨이포인트는 계속)
    mode = '';
    disarm();
    updateUi();
  };

  setInterval(updateUi, 300);

  host.onTopic('slam_status', (message) => {
    slamMode = String(message.data || 'idle');
    updateUi();
  });
  host.onTopic('goal_status', (message) => {
    const text = message.data || '-';
    const level = /fail|error|abort|cancel/i.test(text) ? 'bad'
      : /succeed|reached|done|preview/i.test(text) ? 'ok' : 'warn';
    setLevel(status, text, level);
  });
  window.addEventListener('app-reference', () => { slamMode = 'idle'; setLevel(status, '-'); updateUi(); });  // 앞 로봇의 상태를 지운다

  // ---- costmap ----
  const costmapTitle = document.createElement('div');
  costmapTitle.className = 'muted';
  costmapTitle.textContent = 'COSTMAP (inflation / scaling)';
  body.append(costmapTitle);
  const costmapGrid = document.createElement('div');
  costmapGrid.className = 'moveit-grid';
  body.append(costmapGrid);
  // 값 입력은 라이브 input 대신 클릭 → 확인 다이얼로그로 받는다 (util.js numberDialog).
  // 주행/파라미터 갱신 중에 입력 중인 값이 서버 값으로 덮어써지지 않게 한다.
  const openNumberDialog = numberDialog(body);

  const numberField = (label, value, step) => {
    const wrapper = document.createElement('div');
    wrapper.className = 'moveit-field';
    const name = document.createElement('label');
    name.textContent = label;
    const field = document.createElement('button');
    field.type = 'button';
    field.className = 'value-button';
    field.title = tr('srf-nav.navigation.click_to_change_it');
    let current = Number(value);
    let edited = false;
    const render = () => {
      field.textContent = String(current);
    };
    render();
    field.addEventListener('click', async () => {
      const next = await openNumberDialog(label, current, step);
      if (next === null) return;
      current = next;
      edited = true;
      render();
    });
    wrapper.append(name, field);
    costmapGrid.append(wrapper);
    return {
      element: field,
      get value() { return current; },
      set value(next) {
        if (edited) return;  // 사용자가 수정한 값은 서버 응답으로 덮지 않는다
        const parsed = Number(next);
        if (!Number.isFinite(parsed)) return;
        current = parsed;
        render();
      },
    };
  };
  const globalInflation = numberField('global infl (m)', 0.55, 0.05);
  const globalScaling = numberField('global scale', 3.0, 0.5);
  const localInflation = numberField('local infl (m)', 0.55, 0.05);
  const localScaling = numberField('local scale', 3.0, 0.5);
  const localWidth = numberField('local width (m)', 4.0, 0.5);
  const localHeight = numberField('local height (m)', 4.0, 0.5);
  const costmapState = document.createElement('div');
  costmapState.className = 'muted';
  const costmapRow = buttonRow(body);

  async function applyCostmap() {
    try {
      const global = await host.setParameters('global_costmap', {
        inflation_radius: Number(globalInflation.value),
        cost_scaling_factor: Number(globalScaling.value),
      });
      const local = await host.setParameters('local_costmap', {
        inflation_radius: Number(localInflation.value),
        cost_scaling_factor: Number(localScaling.value),
        width: Number(localWidth.value),
        height: Number(localHeight.value),
      });
      const results = [...(global.results || []), ...(local.results || [])];
      const failed = results.find((item) => !item.successful);
      if (failed) {
        setLevel(status, tr('srf-nav.navigation.costmap_not_changed_2', failed.reason), 'bad');
        return;
      }
      setLevel(status, tr('srf-nav.navigation.costmap_changed'), 'ok');
      costmapState.textContent =
        `g ${globalInflation.value} m / ${globalScaling.value} · ` +
        `l ${localInflation.value} m / ${localScaling.value} / ` +
        `${localWidth.value}x${localHeight.value} m`;
    } catch (error) {
      setLevel(status, tr('srf-nav.navigation.costmap_not_changed_2', error.message), 'bad');
    }
  }

  button(costmapRow, tr('srf-nav.navigation.apply_costmap'), applyCostmap, 'primary');
  body.append(costmapState);

  (async () => {
    try {
      const global = await host.getParameters('global_costmap',
        ['inflation_radius', 'cost_scaling_factor']);
      const local = await host.getParameters('local_costmap',
        ['inflation_radius', 'cost_scaling_factor', 'width', 'height']);
      const assign = (field, values, key) => {
        if (values?.[key] !== undefined) field.value = values[key];
      };
      assign(globalInflation, global.values, 'inflation_radius');
      assign(globalScaling, global.values, 'cost_scaling_factor');
      assign(localInflation, local.values, 'inflation_radius');
      assign(localScaling, local.values, 'cost_scaling_factor');
      assign(localWidth, local.values, 'width');
      assign(localHeight, local.values, 'height');
    } catch (error) {
      setLevel(status, tr('srf-nav.navigation.cannot_read_the_costmap_values', error.message), 'warn');
    }
  })();


  (async () => {
    // 플러그인은 서버가 알려준다 (<노드>/list_plugins): loaded = 지금 쓰는 id · 설명, available = 고를 수 있는 것
    const list = async (node) => {
      const { loaded = [], available = [] } = await host.rpc('nav/list_plugins', { node });
      const all = available.map((item) => String(item.type).split('::').pop()).join(', ');
      return { loaded, tail: all ? ` · ${tr('srf-nav.common.available', all)}` : '' };
    };
    try {
      const { loaded, tail } = await list('planner_server');
      // planner_id 를 비운 목표는 이름 순 첫 플러그인 (planner_server: std::map 의 begin = loaded 첫째)
      const first = loaded[0];
      plannerRow.textContent = first
        ? `${first.id} (${tr(first.description)}) · ${tr('srf-nav.common.all', loaded.map((item) => item.id).join(', '))}${tail}`
        : '-';
    } catch (error) {
      plannerRow.textContent = tr('srf-nav.navigation.cannot_read', error.message);
    }
    try {
      const { loaded, tail } = await list('controller_server');
      controllerRow.textContent = loaded.length ? loaded.map((item) => `${item.id}: ${tr(item.description)}`).join(', ') + tail : '-';
    } catch (error) {
      controllerRow.textContent = tr('srf-nav.navigation.cannot_read', error.message);
    }
  })();

  updateUi();
}
