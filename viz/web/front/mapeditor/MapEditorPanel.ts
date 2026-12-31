// <srf-nav-map-editor>: which map to open, the tool, the brush, the buttons and map.yaml. MapEditorPlugin.ts saves it, MapPicture.ts has the picture
import { elementDefine, eventChangeDelegateLight, eventClickDelegateLight, eventInputDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { t, tr, type Said } from 'srf-viz/i18n';
import { elementOf, setLevel } from 'srf-viz/util';

/** what setLevel takes */
type Level = [text: Said, level?: 'ok' | 'warn' | 'bad' | ''];
export type Tool = 'occupied' | 'free' | 'unknown' | 'start';

export interface MapEditorPanel extends HTMLElement {
  readonly tool: Tool;
  readonly brush: number;
  /** the text of map.yaml */
  yaml: string;
  /** the name of the map that is open, '' = none */
  current(): string;
  /** map.yaml is changed by hand */
  edited(): void;
  open(name: string): void;
  undo(): void;
  zoom(factor: number): void;
  fit(): void;
  save(name: string, overwrite: boolean): void;
  erase(name: string): void;
  showMaps(names: string[]): void;
  showStatus(...status: Level): void;
}

const TOOLS: [Tool, Said][] = [
  ['occupied', t('srf-nav.mapeditor.obstacle_black')],
  ['free', t('srf-nav.mapeditor.free_white')],
  ['unknown', t('srf-nav.mapeditor.unknown_gray')],
  ['start', t('srf-nav.mapeditor.start_of_the_robot_click')],
];

export default (w: Window) => {
  const tagName = 'srf-nav-map-editor';
  if (w.customElements.get(tagName)) return tagName;
  const element = elementOf(w.document);

  @elementDefine(tagName, { window: w })
  class MapEditorPanelImpl extends w.HTMLElement implements MapEditorPanel {
    tool: Tool = 'occupied';
    brush = 3;
    current!: MapEditorPanel['current'];
    edited!: MapEditorPanel['edited'];
    open!: MapEditorPanel['open'];
    undo!: MapEditorPanel['undo'];
    zoom!: MapEditorPanel['zoom'];
    fit!: MapEditorPanel['fit'];
    save!: MapEditorPanel['save'];
    erase!: MapEditorPanel['erase'];
    private text = '';
    private maps: string[] = [];
    private chosen = '';
    private status: Level = [t('srf-nav.mapeditor.choose_a_map')];
    @query('.told') private told!: HTMLElement | null;
    @query('.maps') private list!: HTMLSelectElement | null;
    @query('.tool') private tools!: HTMLSelectElement;
    @query('.brush') private brushRange!: HTMLInputElement;
    @query('textarea') private yamlBox!: HTMLTextAreaElement | null;

    @onConnectedBody
    render() {
      return `
        <style>
          srf-nav-map-editor { display: contents; }
          srf-nav-map-editor textarea { width: 100%; font-family: monospace; margin-top: 6px; box-sizing: border-box; }
        </style>
        <div class="field"><label>${t('srf-nav.mapeditor.status')}</label><div class="value told"></div></div>
        <div class="field"><label>${t('srf-nav.mapeditor.map_2')}</label><select class="maps"></select></div>
        <div class="field"><label>${t('srf-nav.common.tool')}</label><select class="tool"></select></div>
        <div class="field"><label>${t('srf-nav.mapeditor.brush')}</label><input type="range" class="brush" min="1" max="15"></div>
        <div class="btn-row">
          <button type="button" class="open">${t('srf-nav.mapeditor.open')}</button>
          <button type="button" class="undo">${t('srf-nav.mapeditor.undo')}</button>
          <button type="button" class="zoom-in">${t('srf-nav.mapeditor.zoom_in')}</button>
          <button type="button" class="zoom-out">${t('srf-nav.mapeditor.zoom_out')}</button>
          <button type="button" class="fit">${t('srf-nav.mapeditor.fit')}</button>
          <button type="button" class="overwrite primary">${t('srf-nav.mapeditor.save_overwrite')}</button>
          <button type="button" class="erase danger">${t('srf-nav.mapeditor.delete_the_map')}</button>
          <button type="button" class="save-as">${t('srf-nav.mapeditor.save_as')}</button>
        </div>
        <div class="muted">${t((tr) => `map.yaml: ${tr('srf-nav.mapeditor.saved_together_with_the_map')}`)}</div>
        <textarea rows="9" spellcheck="false" placeholder="map.yaml (resolution · origin · thresholds)"></textarea>
      `;
    }

    get yaml() { return this.text; }
    set yaml(text: string) {
      this.text = text;
      if (this.yamlBox) this.yamlBox.value = text;
    }

    showMaps(names: string[]) {
      this.maps = names;
      this.chosen = this.chosen ? names.find((name) => name === this.chosen) ?? '' : names[0] ?? '';  // the first one when none was chosen, also before there is a body
      this.drawMaps();
    }

    showStatus(...status: Level) {
      this.status = status;
      if (this.told) setLevel(this.told, ...status);
    }

    /** also when it was told before there was a body */
    @onConnectedAfter
    draw() {
      setLevel(this.told!, ...this.status);
      this.tools.replaceChildren(...TOOLS.map(([value, label]) => Object.assign(element('option', '', label), { value })));
      this.tools.value = this.tool;
      this.brushRange.value = String(this.brush);
      this.yamlBox!.value = this.text;
      this.drawMaps();
    }

    private drawMaps() {
      if (!this.list) return;
      this.list.replaceChildren(...this.maps.map((name) => Object.assign(element('option', '', name), { value: name })));
      this.list.value = this.chosen;
    }

    @eventChangeDelegateLight('.maps')
    onChoose() { this.chosen = this.list!.value; }

    @eventChangeDelegateLight('.tool')
    onTool() { this.tool = this.tools.value as Tool; }

    @eventInputDelegateLight('.brush')
    onBrush() { this.brush = Number(this.brushRange.value); }

    @eventInputDelegateLight('textarea')
    onYaml() {
      this.text = this.yamlBox!.value;
      this.edited();
    }

    @eventClickDelegateLight('.open')
    onOpen() { if (this.chosen) this.open(this.chosen); }

    @eventClickDelegateLight('.undo')
    onUndo() { this.undo(); }

    @eventClickDelegateLight('.zoom-in')
    onZoomIn() { this.zoom(1.5); }

    @eventClickDelegateLight('.zoom-out')
    onZoomOut() { this.zoom(1 / 1.5); }

    @eventClickDelegateLight('.fit')
    onFit() { this.fit(); }

    @eventClickDelegateLight('.overwrite')
    onOverwrite() {
      const name = this.current();
      if (name && w.confirm(tr('srf-nav.mapeditor.overwrite_the_original_stays_in_2', name))) this.save(name, true);
    }

    @eventClickDelegateLight('.erase')
    onErase() {
      const name = this.chosen;
      if (name && w.confirm(tr('srf-nav.mapeditor.delete_the_whole_folder_of_2', name))) this.erase(name);
    }

    @eventClickDelegateLight('.save-as')
    onSaveAs() {
      const current = this.current(), name = current && w.prompt(tr('srf-nav.mapeditor.name_of_the_new_map'), `${current}_edit`)?.trim();
      if (!name) return;
      // 저장은 늘 한 번 더 묻는다. 이미 있는 이름이면 새로 만드는 것이 아니라 그 지도를 덮어쓰는 것이니 그렇게 알린다 (원본은 .bak 에 남는다)
      if (w.confirm(tr(this.maps.includes(name) ? 'srf-nav.mapeditor.the_map_is_already_there_2' : 'srf-nav.mapeditor.save_it_as_a_new_2', name))) this.save(name, false);
    }
  }

  return tagName;
};
