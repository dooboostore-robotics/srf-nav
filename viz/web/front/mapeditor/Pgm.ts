import { tr } from 'srf-viz/i18n';

/** map.pgm 그대로 (P5): 0 = 장애물, 254 = 빈 곳, 205 = 모름 */
export class Pgm {
  private constructor(readonly width: number, readonly height: number, private readonly header: Uint8Array, public data: Uint8Array) {}

  static parse(bytes: Uint8Array) {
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
    return new Pgm(width, height, bytes.slice(0, pos), bytes.slice(pos, pos + width * height));
  }

  bytes() {
    const bytes = new Uint8Array(this.header.length + this.data.length);
    bytes.set(this.header);
    bytes.set(this.data, this.header.length);
    return bytes;
  }

  /** 둥근 붓으로 (x0, y0) 에서 (x, y) 까지 잇는다: 빠르게 끌어도 끊기지 않게 */
  line([x0, y0]: readonly [number, number], [x, y]: readonly [number, number], radius: number, value: number) {
    const steps = Math.max(Math.abs(x - x0), Math.abs(y - y0), 1);
    for (let s = 0; s <= steps; s += 1) this.dot(Math.round(x0 + (x - x0) * s / steps), Math.round(y0 + (y - y0) * s / steps), radius, value);
  }

  private dot(cx: number, cy: number, radius: number, value: number) {
    for (let dy = -radius; dy <= radius; dy += 1) {
      for (let dx = -radius; dx <= radius; dx += 1) {
        const px = cx + dx, py = cy + dy;
        if (dx * dx + dy * dy <= radius * radius + radius && px >= 0 && py >= 0 && px < this.width && py < this.height) this.data[py * this.width + px] = value;
      }
    }
  }
}
