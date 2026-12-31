import { t, tr } from 'srf-viz/i18n';
import type { EditedMap } from './EditedMap.ts';
import type { MapEditorHost } from './MapEditorHost.ts';
import defineMapEditorPanel, { type MapEditorPanel } from './MapEditorPanel.ts';
import { MapFiles } from './MapFiles.ts';
import defineMapPicture, { type MapPicture } from './MapPicture.ts';

const PAINT = { occupied: 0, free: 254, unknown: 205 };

/** 지도 편집기: 지도 목록에서 하나를 불러와 셀을 칠하고, 덮어쓰거나 새 이름으로 저장한다. 가운데 탭은 그림, 오른쪽은 도구 */
export class MapEditorPlugin implements SrfViz.PluginDefinition {
  private readonly files: MapFiles;
  private readonly panel: MapEditorPanel;
  private readonly picture: MapPicture;
  private map: EditedMap | null = null;
  /** 저장하지 않은 것이 있다 (map.yaml 의 글도) */
  private dirty = false;
  private last: [x: number, y: number] = [0, 0];
  readonly main: SrfViz.PluginMain<MapPicture>;
  readonly menu: SrfViz.PluginMenu<MapEditorPanel>;

  constructor(private readonly host: MapEditorHost) {
    const { window } = host, title = t('srf-nav.common.map_editor');
    this.files = new MapFiles(host);
    const picture = this.picture = window.document.createElement(defineMapPicture(window)) as MapPicture;
    const panel = this.panel = window.document.createElement(defineMapEditorPanel(window)) as MapEditorPanel;
    this.main = { title, factory: picture };
    this.menu = { title, factory: panel };
    picture.pressed = (x, y) => this.press(x, y);
    picture.dragged = (x, y) => this.drag(x, y);
    panel.current = () => this.map?.name ?? '';
    panel.edited = () => { this.dirty = true; if (this.map) this.map.yaml = panel.yaml; };
    panel.open = (name) => this.open(name);
    panel.save = (name, overwrite) => this.save(name, overwrite);
    panel.erase = (name) => this.erase(name);
    panel.undo = () => { this.map?.undo(); picture.draw(); };
    panel.zoom = (factor) => picture.zoomBy(factor);
    panel.fit = () => picture.fit();
    host.subscribe('map_list', ({ data }) => panel.showMaps(this.namesOf(data)));
  }

  /** map_list = [{name, origin, id}, ...] */
  private namesOf(text: unknown): string[] {
    let maps: { name: string }[] = [];
    try { maps = JSON.parse(String(text || '[]')); } catch { /* 깨진 JSON */ }
    return Array.isArray(maps) ? maps.map(({ name }) => name) : [];
  }

  private press(x: number, y: number) {
    const map = this.map!;
    this.last = [x, y];
    if (this.panel.tool === 'start') map.placeStart(x, y);
    else map.keep();
    this.drag(x, y, true);
  }

  private drag(x: number, y: number, first = false) {
    const map = this.map!, { tool, brush } = this.panel;
    if (tool !== 'start') map.pgm.line(this.last, [x, y], brush - 1, PAINT[tool]);
    else if (!first) map.turnStart(x, y);
    this.last = [x, y];
    this.dirty = true;
    this.picture.draw();
  }

  private async open(name: string) {
    const { panel } = this;
    if (this.dirty && !this.host.window.confirm(tr('srf-nav.mapeditor.there_are_changes_that_are'))) return;
    try {
      const map = this.map = await this.files.open(name);
      this.dirty = false;
      panel.yaml = map.yaml;
      this.picture.open(map);
      panel.showStatus(`${name} ${map.pgm.width}×${map.pgm.height}`, 'ok');
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.cannot_open_2', (error as Error).message || error), 'bad');
    }
  }

  private async save(name: string, overwrite: boolean) {
    const { map, panel } = this;
    if (!map) { this.host.toast(t('srf-nav.mapeditor.open_a_map_first')); return; }
    panel.showStatus(t('srf-nav.mapeditor.saving_2', name), 'warn');
    try {
      const { ok, message } = await this.files.save(map, name, overwrite);
      panel.showStatus(ok ? `${name}: ${message}` : t('srf-nav.mapeditor.not_saved_2', message), ok ? 'ok' : 'bad');
      if (!ok) return;
      this.dirty = map.startChanged = false;
      if (!overwrite) map.name = name;
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.not_saved_2', (error as Error).message), 'bad');
    }
  }

  private async erase(name: string) {
    const { panel } = this;
    try {
      const { result, message } = await this.files.erase(name);
      panel.showStatus(result ? t('srf-nav.mapeditor.deleted_2', name) : t('srf-nav.mapeditor.not_deleted_2', message || ''), result ? 'ok' : 'bad');
      if (!result || this.map?.name !== name) return;
      this.map = null;
      this.dirty = false;
      this.picture.clear();
      panel.yaml = '';
    } catch (error) {
      panel.showStatus(t('srf-nav.mapeditor.not_deleted_2', (error as Error).message || error), 'bad');
    }
  }
}
