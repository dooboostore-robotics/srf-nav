/**
 * 풀어 둔 높이 층 costmap (<name>/costmap_voxels — 드론): 장애물은 불투명한 껍질 (위가 뚫린 면은 밝게, 옆면은 높이에 따라 어둡게 → 모양이 읽힌다),
 * 팽창은 그 둘레의 안개 — 비용이 낮을수록 (바깥) 옅고, 점이 칸보다 커서 겹치므로 20 cm 층 경계가 안 보인다.
 * 점의 16 번째 바이트 = 종류 (costmap_node 의 voxel_cloud): 비용 1 ~ 253 · 장애물 254 · 위가 뚫린 장애물 255
 */
export class Voxels {
  /** solid: 앞의 것부터 이만큼이 껍질 · cell: 점 사이 (m) */
  private constructor(readonly xyz: Float32Array, readonly color: Uint8Array, readonly count: number, readonly solid: number, readonly cell: number) {}

  /** resolution: 바닥 칸의 크기 (m). null = 읽을 수 없는 점 묶음 */
  static of(cloud: SrfViz.Messages[21], resolution: number): Voxels | null {
    const field = (key: string) => cloud.fields.find((f) => f.name === key);
    const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
    const count = cloud.width * cloud.height, step = cloud.point_step;
    if (!fx || !fy || !fz || !frgb || !step || cloud.data.length < count * step) return null;
    const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
    const kindOf = (rgb: number) => Math.max(1, rgb >>> 24);
    let solid = 0, low = Infinity, high = -Infinity;
    const heights = new Set<number>();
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
    return new Voxels(xyz, color, count * parts, solid, layer / parts);
  }
}
