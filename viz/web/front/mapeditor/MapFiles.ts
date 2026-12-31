import { tr } from 'srf-viz/i18n';
import { EditedMap } from './EditedMap.ts';
import type { Done, MapEditorHost } from './MapEditorHost.ts';
import { Pgm } from './Pgm.ts';

const CHUNK = 30000;  // 원본 바이트 (base64 로 40000자 < 서비스 문자열 한도 64KB): 조각으로 주고받는다

/** 로봇 쪽 map_catalog 가 가진 지도 파일 (RPC map/image · map/image_put · map/delete) */
export class MapFiles {
  constructor(private readonly host: MapEditorHost) {}

  async open(name: string) {
    const image = (offset: number) => this.host.callService('map/image', { name, offset, length: CHUNK });
    let first: Awaited<ReturnType<typeof image>> | null = null, got = 0;
    let bytes = new Uint8Array();
    while (!first || got < bytes.length) {
      const reply = await image(got);
      if (!reply.ok) throw new Error(reply.message || tr('srf-nav.mapeditor.no_answer'));
      if (!first) { first = reply; bytes = new Uint8Array(reply.total); }
      const part = Uint8Array.from(this.host.window.atob(reply.pgm), (c) => c.charCodeAt(0));
      if (!part.length) throw new Error(tr('srf-nav.mapeditor.the_map_was_cut_off'));
      bytes.set(part, got);
      got += part.length;
    }
    return new EditedMap(name, Pgm.parse(bytes), first.yaml || '', first.start || null);
  }

  /** overwrite: 그 지도 위에 (원본은 map.pgm.bak 에 남는다). 아니면 새 이름으로 */
  async save(map: EditedMap, name: string, overwrite: boolean) {
    const bytes = map.pgm.bytes();
    let reply: Done = { ok: false, message: '' };
    for (let offset = 0; offset < bytes.length; offset += CHUNK) {
      reply = await this.host.callService('map/image_put', { name, from: overwrite ? '' : map.name, offset, total: bytes.length, yaml: map.yaml, start: map.startChanged ? map.start : undefined, pgm: this.toBase64(bytes.subarray(offset, offset + CHUNK)) });
      if (!reply.ok) break;
    }
    return reply;
  }

  erase(name: string) { return this.host.callService('map/delete', { name }); }

  private toBase64(bytes: Uint8Array) { return this.host.window.btoa(String.fromCharCode(...bytes)); }
}
