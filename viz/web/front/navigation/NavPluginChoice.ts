// <srf-nav-plugin-choice>: the planner or the controller in use, and the others it can be. ServerPluginChoice.ts asks the node and hands the answer over
import { elementDefine, eventChangeDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { say, type Said } from 'srf-viz/i18n';
import { elementOf } from 'srf-viz/util';

export interface NavPluginChoice extends HTMLElement {
  label: Said;
  choose(plugin: string): void;
  /** locked: it can only be looked at */
  show(options: string[][], value: string, locked: boolean, note: Said): void;
}

export default (w: Window) => {
  const tagName = 'srf-nav-plugin-choice';
  if (w.customElements.get(tagName)) return tagName;
  const element = elementOf(w.document);

  @elementDefine(tagName, { window: w })
  class NavPluginChoiceImpl extends w.HTMLElement implements NavPluginChoice {
    label: Said = '';
    choose!: NavPluginChoice['choose'];
    private options: string[][] = [];
    private value = '';
    private locked = false;
    private note: Said = '';
    @query('.name') private name!: HTMLElement;
    @query('select') private list!: HTMLSelectElement | null;
    @query('.note') private noteText!: HTMLElement;

    // the name is above and the list as wide as the panel: a long name does not run into it
    @onConnectedBody
    render() {
      return `
        <style>
          srf-nav-plugin-choice { display: contents; }
          srf-nav-plugin-choice .moveit-field { margin-bottom: 10px; }
          srf-nav-plugin-choice .note { font-size: 11px; line-height: 1.4; }
        </style>
        <div class="moveit-field"><label class="name"></label><select></select><div class="muted note"></div></div>
      `;
    }

    show(options: string[][], value: string, locked: boolean, note: Said) {
      const same = JSON.stringify(options) === JSON.stringify(this.options);
      Object.assign(this, { options, value, locked, note });
      if (same) this.draw(); else this.drawList();
    }

    /** apart from draw(): it closes a list that is open */
    @onConnectedAfter
    drawList() {
      if (!this.list) return;
      this.list.replaceChildren(...this.options.map(([value, text]) => Object.assign(element('option', '', text), { value })));
      this.draw();
    }

    @eventChangeDelegateLight('select')
    onChoose() {
      this.value = this.list!.value;
      this.locked = true;  // until the node has answered
      this.draw();
      this.choose(this.value);
    }

    private draw() {
      if (!this.list) return;
      say(this.name, this.label);
      this.list.value = this.value;
      this.list.disabled = this.locked;
      say(this.noteText, this.note);
    }
  }

  return tagName;
};
