// <srf-nav-map-picture>: the map that is open, large enough to paint on. It zooms and scrolls by itself, and tells which cell is pressed
import { elementDefine, eventContextmenu, eventPointerdown, eventPointermove, eventPointerup, eventWheel, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import type { EditedMap } from './EditedMap.ts';

export interface MapPicture extends HTMLElement {
  /** the first press, and then each move until it is let go: the pixel of the map */
  pressed(x: number, y: number): void;
  dragged(x: number, y: number): void;
  open(map: EditedMap): void;
  clear(): void;
  /** the map was changed */
  draw(): void;
  /** x · y: the place in this element that stays where it is. Without them: the middle */
  zoomBy(factor: number, x?: number, y?: number): void;
  fit(): void;
}

const LEAST = 0.5, MOST = 32;  // 큰 지도는 32 배까지 (칸 하나가 32 화소)

export default (w: Window) => {
  const tagName = 'srf-nav-map-picture';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class MapPictureImpl extends w.HTMLElement implements MapPicture {
    pressed!: MapPicture['pressed'];
    dragged!: MapPicture['dragged'];
    private map: EditedMap | null = null;
    private zoom = 4;
    private painting = false;
    private pan: { x: number; y: number } | null = null;
    @query('canvas') private canvas!: HTMLCanvasElement | null;

    @onConnectedBody
    render() {
      return `
        <style>
          srf-nav-map-picture { display: block; overflow: auto; width: 100%; height: 100%; }
          srf-nav-map-picture canvas { image-rendering: pixelated; cursor: crosshair; touch-action: none; background: #888; }
        </style>
        <canvas></canvas>
      `;
    }

    open(map: EditedMap) {
      this.map = map;
      this.zoom = Math.max(LEAST, Math.min(8, 700 / Math.max(map.pgm.width, map.pgm.height)));
      this.resize();
    }

    clear() {
      this.map = null;
      this.canvas?.getContext('2d')!.clearRect(0, 0, this.canvas.width, this.canvas.height);
    }

    /** also when a map was opened before there was a body */
    @onConnectedAfter
    resize() {
      const { canvas, map, zoom } = this;
      if (!canvas || !map) return;
      const { width, height } = map.pgm;
      if (canvas.width !== width || canvas.height !== height) Object.assign(canvas, { width, height });
      canvas.style.width = `${width * zoom}px`;
      canvas.style.height = `${height * zoom}px`;
      this.draw();
    }

    draw() {
      const { canvas, map } = this;
      if (!canvas || !map) return;
      const { width, height, data } = map.pgm, context = canvas.getContext('2d')!, image = context.createImageData(width, height);
      data.forEach((value, i) => image.data.set([value, value, value, 255], i * 4));
      context.putImageData(image, 0, 0);
      if (map.start) this.drawStart(context, map, map.start);
    }

    /** 출발 위치: 점 + 방향 화살표 */
    private drawStart(context: CanvasRenderingContext2D, map: EditedMap, start: NonNullable<EditedMap['start']>) {
      const { x, y } = map.toPixel(start), length = 0.25 / map.geometry().resolution;
      context.lineWidth = Math.max(1, 2 / this.zoom);
      context.strokeStyle = context.fillStyle = '#2ee6a6';
      context.beginPath();
      context.arc(x, y, Math.max(1.5, 5 / this.zoom), 0, Math.PI * 2);
      context.fill();
      context.beginPath();
      context.moveTo(x, y);
      context.lineTo(x + Math.cos(start.yaw) * length, y - Math.sin(start.yaw) * length);
      context.stroke();
    }

    zoomBy(factor: number, x = this.clientWidth / 2, y = this.clientHeight / 2) {
      if (!this.map) return;
      const next = Math.min(MOST, Math.max(LEAST, this.zoom * factor)), ratio = next / this.zoom, left = this.scrollLeft + x, top = this.scrollTop + y;
      this.zoom = next;
      this.resize();
      this.scrollLeft = left * ratio - x;
      this.scrollTop = top * ratio - y;
    }

    fit() {
      if (!this.map) return;
      const { width, height } = this.map.pgm;
      this.zoom = Math.max(LEAST, Math.min(this.clientWidth / width, this.clientHeight / height));
      this.resize();
    }

    @eventWheel('$this', { passive: false })
    onWheel(event: WheelEvent) {
      event.preventDefault();
      const { left, top } = this.getBoundingClientRect();
      this.zoomBy(event.deltaY < 0 ? 1.25 : 0.8, event.clientX - left, event.clientY - top);
    }

    @eventContextmenu('$this')
    onMenu(event: Event) { event.preventDefault(); }

    /** 왼쪽 단추로 칠하고, 가운데 · 오른쪽 단추로 옮긴다 */
    @eventPointerdown('$this')
    onDown(event: PointerEvent) {
      if (!this.map || event.target !== this.canvas) return;
      if (event.button !== 0) {
        this.pan = { x: this.scrollLeft + event.clientX, y: this.scrollTop + event.clientY };
        this.setPointerCapture(event.pointerId);
        return;
      }
      this.painting = true;
      this.canvas!.setPointerCapture(event.pointerId);
      this.pressed(...this.pixel(event));
    }

    @eventPointermove('$this')
    onMove(event: PointerEvent) {
      if (this.pan) this.scrollTo(this.pan.x - event.clientX, this.pan.y - event.clientY);
      else if (this.painting && this.map) this.dragged(...this.pixel(event));
    }

    @eventPointerup('$this')
    onUp() {
      this.pan = null;
      this.painting = false;
    }

    private pixel({ clientX, clientY }: PointerEvent): [x: number, y: number] {
      const { left, top, width, height } = this.canvas!.getBoundingClientRect(), { pgm } = this.map!;
      return [Math.floor((clientX - left) / width * pgm.width), Math.floor((clientY - top) / height * pgm.height)];
    }
  }

  return tagName;
};
