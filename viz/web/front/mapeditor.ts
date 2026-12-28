import { t, tr } from 'srf-viz/i18n';
import { element } from 'srf-viz/util';
import defineMapEditorPanel, { type MapEditorPanel } from './MapEditorPanel.ts';

// 지도 편집기: 지도 목록에서 하나를 불러와 셀을 칠하고, 덮어쓰기(원본은 map.pgm.bak) 또는 새 이름으로 저장한다.
// map.pgm 그대로 다룬다 (0 = 장애물, 254 = 빈 곳, 205 = 모름). 파일은 로봇 쪽 map_catalog 가 가진다 (RPC map/image · map/image_put).
type Pgm = { width: number; height: number; header: Uint8Array; data: Uint8Array };
/** 로봇의 출발 위치 (map 좌표) */
type Start = { x: number; y: number; yaw: number };
type Done = { ok: boolean; message?: string };
type EditorHost = {
  onTopic(name: 'map_list', callback: (message: SrfViz.Messages[2]) => void): () => void;
  rpc(method: 'map/image', params: { name: string; offset: number; length: number }): Promise<Done & { total: number; pgm: string; yaml?: string; start?: Start }>;
  rpc(method: 'map/image_put', params: { name: string; from: string; offset: number; total: number; yaml: string; start?: Start | null; pgm: string }): Promise<Done>;
  rpc(method: 'map/delete', params: { name: string }): Promise<{ result: boolean; message?: string }>;
} & SrfViz.Host;

const PAINT: Record<string, number> = { occupied: 0, free: 254, unknown: 205 };
const UNDO_LIMIT = 30;
const CHUNK = 30000;  // 원본 바이트 (base64 로 40000자 < 서비스 문자열 한도 64KB)

function parsePgm(bytes: Uint8Array): Pgm {
  let pos = 0;
  const token = () => {
    for (;;) {
      while (pos < bytes.length && /\s/.test(String.fromCharCode(bytes[pos]))) pos += 1;
      if (bytes[pos] !== 0x23) break;
      while (pos < bytes.length && bytes[pos] !== 0x0a) pos += 1;
    }
    let text = '';
    while (pos < bytes.length && !/\s/.test(String.fromCharCode(bytes[pos]))) text += String.fromCharCode(bytes[pos++]);
    return text;
  };
  if (token() !== 'P5') throw new Error(tr('srf-nav.mapeditor.not_a_p5_pgm'));
  const width = Number(token()), height = Number(token());
  token();  // maxval
  pos += 1;  // 헤더 끝 공백 한 칸
  return { width, height, header: bytes.slice(0, pos), data: bytes.slice(pos, pos + width * height) };
}

const toBytes = (b64: string) => Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
function toBase64(bytes: Uint8Array) {
  let text = '';
  for (let i = 0; i < bytes.length; i += 0x8000) text += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
  return btoa(text);
}

export function mapeditor(host: EditorHost) {
  const view = host.addView({ id: 'mapeditor', title: t('srf-nav.common.map_editor') });
  const body = host.addPanel(t('srf-nav.common.map_editor'));
  const panel = document.createElement(defineMapEditorPanel(window)) as MapEditorPanel;
  panel.current = () => current?.name ?? '';
  panel.edited = () => { dirty = true; };

  const canvas = element('canvas');
  canvas.style.cssText = 'image-rendering:pixelated; cursor:crosshair; touch-action:none; background:#888;';
  const wrap = element('div');
  wrap.style.cssText = 'overflow:auto; width:100%; height:100%;';
  wrap.append(canvas);
  view.panel.append(wrap);
  const context = canvas.getContext('2d')!;

  let start: Start | null = null;  // role=start 마커
  let startChanged = false;
  let current: Pgm & { name: string } | null = null;
  let undo: Uint8Array[] = [];
  let zoom = 4;
  let dirty = false;

  // map.yaml 의 resolution · origin 으로 화소 ↔ map 좌표 (PGM 첫 행이 위쪽 = 가장 큰 y)
  const geo = () => {
    const res = Number((panel.yaml.match(/^resolution:\s*([-\d.eE+]+)/m) || [])[1]) || 0.05;
    const o = (panel.yaml.match(/^origin:\s*\[([^\]]*)\]/m) || [])[1]?.split(',').map(Number) || [0, 0, 0];
    return { res, ox: o[0] || 0, oy: o[1] || 0 };
  };
  const toWorld = (px: number, py: number) => { const g = geo(); return { x: g.ox + (px + 0.5) * g.res, y: g.oy + (current!.height - py - 0.5) * g.res }; };
  const toPixel = (x: number, y: number) => { const g = geo(); return { x: (x - g.ox) / g.res - 0.5, y: current!.height - (y - g.oy) / g.res - 0.5 }; };
  const redraw = () => {
    if (!current) return;
    const image = context.createImageData(current.width, current.height);
    for (let i = 0; i < current.data.length; i += 1) {
      const v = current.data[i];
      image.data.set([v, v, v, 255], i * 4);
    }
    context.putImageData(image, 0, 0);
    if (start) {  // 출발 위치: 점 + 방향 화살표
      const p = toPixel(start.x, start.y), len = 0.25 / geo().res;
      context.lineWidth = Math.max(1, 2 / zoom);
      context.strokeStyle = context.fillStyle = '#2ee6a6';
      context.beginPath(); context.arc(p.x, p.y, Math.max(1.5, 5 / zoom), 0, Math.PI * 2); context.fill();
      context.beginPath(); context.moveTo(p.x, p.y);
      context.lineTo(p.x + Math.cos(start.yaw) * len, p.y - Math.sin(start.yaw) * len); context.stroke();
    }
  };
  const fit = () => {
    if (!current) return;
    canvas.style.width = `${current.width * zoom}px`;
    canvas.style.height = `${current.height * zoom}px`;
  };

  const image = (name: string, offset: number) => host.rpc('map/image', { name, offset, length: CHUNK });
  panel.open = async (name) => {
    if (dirty && !window.confirm(tr('srf-nav.mapeditor.there_are_changes_that_are'))) return;
    try {
      // 서비스 문자열이 64KB 까지라 조각으로 받는다
      let first: Awaited<ReturnType<typeof image>> | null = null, total = 0, parts: Uint8Array[] = [];
      for (let got = 0; !first || got < total;) {
        const reply = await image(name, got);
        if (!reply.ok) throw new Error(reply.message || tr('srf-nav.mapeditor.no_answer'));
        first = first || reply; total = reply.total;
        const part = toBytes(reply.pgm);
        if (!part.length) throw new Error(tr('srf-nav.mapeditor.the_map_was_cut_off'));
        parts.push(part); got += part.length;
      }
      const all = new Uint8Array(total);
      let at = 0;
      for (const part of parts) { all.set(part, at); at += part.length; }
      const pgm = parsePgm(all);
      current = { name, ...pgm };
      canvas.width = pgm.width; canvas.height = pgm.height;
      zoom = Math.max(0.5, Math.min(8, 700 / Math.max(pgm.width, pgm.height)));
      panel.yaml = first!.yaml || '';
      start = first!.start || null; startChanged = false;
      undo = []; dirty = false;
      fit(); redraw();
      panel.showStatus(`${current.name} ${pgm.width}×${pgm.height}`, 'ok');
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.cannot_open_2', (error as Error).message || error), 'bad');
    }
  };
  panel.save = async (name, overwrite) => {
    if (!current) { host.toast(t('srf-nav.mapeditor.open_a_map_first')); return; }
    const bytes = new Uint8Array(current.header.length + current.data.length);
    bytes.set(current.header); bytes.set(current.data, current.header.length);
    panel.showStatus(t('srf-nav.mapeditor.saving_2', name), 'warn');
    try {
      let reply: Done = { ok: false, message: '' };
      for (let at = 0; at < bytes.length; at += CHUNK) {
        reply = await host.rpc('map/image_put', { name, from: overwrite ? '' : current.name, offset: at, total: bytes.length, yaml: panel.yaml, start: startChanged ? start : undefined,
                                                   pgm: toBase64(bytes.subarray(at, at + CHUNK)) });
        if (!reply.ok) break;
      }
      panel.showStatus(reply.ok ? `${name}: ${reply.message}` : t('srf-nav.mapeditor.not_saved_2', reply.message), reply.ok ? 'ok' : 'bad');
      if (reply.ok) { dirty = false; startChanged = false; if (!overwrite) { current.name = name; } }
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.not_saved_2', (error as Error).message), 'bad');
    }
  };

  panel.undo = () => {
    if (!current || !undo.length) return;
    current.data = undo.pop()!; redraw();
  };
  // 줌: 휠은 커서 자리를 고정한 채 확대·축소, 가운데·오른쪽 버튼 드래그나 스크롤바로 이동. 큰 지도는 32 배까지 (칸 하나가 32 화소)
  const zoomAt = (factor: number, cx = wrap.clientWidth / 2, cy = wrap.clientHeight / 2) => {
    if (!current) return;
    const next = Math.min(32, Math.max(0.5, zoom * factor));
    const ratio = next / zoom;
    const wx = wrap.scrollLeft + cx, wy = wrap.scrollTop + cy;
    zoom = next; fit(); redraw();
    wrap.scrollLeft = wx * ratio - cx; wrap.scrollTop = wy * ratio - cy;
  };
  panel.zoom = zoomAt;
  panel.fit = () => { if (!current) return; zoom = Math.max(0.5, Math.min(wrap.clientWidth / current.width, wrap.clientHeight / current.height)); fit(); };
  panel.erase = async (name) => {
    try {
      const reply = await host.rpc('map/delete', { name });
      panel.showStatus(reply.result ? t('srf-nav.mapeditor.deleted_2', name) : t('srf-nav.mapeditor.not_deleted_2', reply.message || ''), reply.result ? 'ok' : 'bad');
      if (reply.result && current?.name === name) { current = null; start = null; dirty = false; context.clearRect(0, 0, canvas.width, canvas.height); panel.yaml = ''; }
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.not_deleted_2', (error as Error).message || error), 'bad');
    }
  };
  body.append(panel);

  // 드래그로 칠하기. 한 획이 undo 한 단계다.
  let painting = false, last: [x: number, y: number] | null = null;
  const placeStart = (event: PointerEvent, first: boolean) => {
    const rect = canvas.getBoundingClientRect();
    const px = Math.floor((event.clientX - rect.left) / rect.width * current!.width);
    const py = Math.floor((event.clientY - rect.top) / rect.height * current!.height);
    const w = toWorld(px, py);
    if (first) start = { x: w.x, y: w.y, yaw: start?.yaw ?? 0 };
    else start!.yaw = Math.atan2(w.y - start!.y, w.x - start!.x);
    startChanged = dirty = true; redraw();
  };
  const paint = (event: PointerEvent) => {
    const rect = canvas.getBoundingClientRect();
    const x = Math.floor((event.clientX - rect.left) / rect.width * current!.width);
    const y = Math.floor((event.clientY - rect.top) / rect.height * current!.height);
    const radius = panel.brush - 1, value = PAINT[panel.tool];
    // 이전 점과 이어 칠한다 (빠르게 끌어도 끊기지 않게)
    const [x0, y0] = last || [x, y];
    const steps = Math.max(Math.abs(x - x0), Math.abs(y - y0), 1);
    for (let s = 0; s <= steps; s += 1) {
      const cx = Math.round(x0 + (x - x0) * s / steps), cy = Math.round(y0 + (y - y0) * s / steps);
      for (let dy = -radius; dy <= radius; dy += 1) {
        for (let dx = -radius; dx <= radius; dx += 1) {
          const px = cx + dx, py = cy + dy;
          if (dx * dx + dy * dy <= radius * radius + radius && px >= 0 && py >= 0 && px < current!.width && py < current!.height) {
            current!.data[py * current!.width + px] = value;
          }
        }
      }
    }
    last = [x, y]; dirty = true; redraw();
  };
  wrap.addEventListener('wheel', (event) => {
    event.preventDefault();
    const rect = wrap.getBoundingClientRect();
    zoomAt(event.deltaY < 0 ? 1.25 : 0.8, event.clientX - rect.left, event.clientY - rect.top);
  }, { passive: false });
  let pan: { x: number; y: number } | null = null;
  wrap.addEventListener('contextmenu', (event) => event.preventDefault());
  wrap.addEventListener('pointermove', (event) => {
    if (!pan) return;
    wrap.scrollLeft = pan.x - event.clientX; wrap.scrollTop = pan.y - event.clientY;
  });
  wrap.addEventListener('pointerup', () => { pan = null; });
  canvas.addEventListener('pointerdown', (event) => {
    if (!current) return;
    if (event.button !== 0) {  // 가운데·오른쪽 버튼: 이동
      pan = { x: wrap.scrollLeft + event.clientX, y: wrap.scrollTop + event.clientY };
      wrap.setPointerCapture(event.pointerId);
      return;
    }
    painting = true; last = null; canvas.setPointerCapture(event.pointerId);
    if (panel.tool === 'start') { placeStart(event, true); return; }
    undo.push(current.data.slice()); if (undo.length > UNDO_LIMIT) undo.shift();
    paint(event);
  });
  canvas.addEventListener('pointermove', (event) => { if (painting) { if (panel.tool === 'start') placeStart(event, false); else paint(event); } });
  canvas.addEventListener('pointerup', () => { painting = false; });

  host.onTopic('map_list', (message) => {
    let maps: { name: string }[] = [];  // map_list = [{name, origin, id}, ...]
    try { maps = JSON.parse(String(message.data || '[]')); } catch { /* 깨진 JSON */ }
    panel.showMaps(Array.isArray(maps) ? maps.map(({ name }) => name) : []);
  });
}
