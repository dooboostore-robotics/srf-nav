// <srf-nav-navigation>: the goal of the robot (one or several), where it is now, stop, the planner and the controller, and the costmap values.
// It only shows and calls: what is on the map, and what goes to the robot, is in Goals.ts
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query, queryAll } from '@dooboostore/simple-web-component';
import { say, t, type Said } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';

/** what a press on the map does: '' = nothing */
export type Mode = '' | 'preview' | 'move' | 'waypoint';
/** what setLevel takes */
type Level = [text: Said, level?: 'ok' | 'warn' | 'bad' | ''];
/** posing: the next press on the map is where the robot is (initialpose) */
type State = { mode: Mode; posing: boolean; waypoints: number; slam: string };
const COSTMAP = {
  globalInflation: ['global infl (m)', 0.55],
  globalScaling: ['global scale', 3.0],
  localInflation: ['local infl (m)', 0.55],
  localScaling: ['local scale', 3.0],
  localWidth: ['local width (m)', 4.0],
  localHeight: ['local height (m)', 4.0],
} as const;
type Field = keyof typeof COSTMAP;
export type CostmapValues = Record<Field, number>;

export interface NavigationPanel extends HTMLElement {
  /** the planner and the controller */
  choices: HTMLElement[];
  /** the button of srf-map's InitialPose.ts */
  pose: HTMLElement;
  stop(): void;
  /** one goal: arms the map, or sends the goal that is put down in 3D */
  single(preview: boolean): void;
  addWaypoints(): void;
  sendWaypoints(preview: boolean): void;
  clearWaypoints(): void;
  /** asks for a number. null: not changed */
  ask(label: string, value: number): Promise<number | null>;
  applyCostmap(values: CostmapValues): void;
  show(state: State): void;
  showStatus(...status: Level): void;
  /** how far it is to the goal that was sent from here, in m. null: nothing is on its way */
  showLeft(distance: number | null): void;
  /** one line for each target. Empty: there is only one */
  showTargets(lines: string[]): void;
  /** what the nodes have. A value that the user changed stays */
  showCostmap(values: Partial<CostmapValues>): void;
  showApplied(text: string): void;
}

export default (w: Window) => {
  const tagName = 'srf-nav-navigation';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class NavigationPanelImpl extends w.HTMLElement implements NavigationPanel {
    choices: HTMLElement[] = [];
    pose!: HTMLElement;
    stop!: NavigationPanel['stop'];
    single!: NavigationPanel['single'];
    addWaypoints!: NavigationPanel['addWaypoints'];
    sendWaypoints!: NavigationPanel['sendWaypoints'];
    clearWaypoints!: NavigationPanel['clearWaypoints'];
    ask!: NavigationPanel['ask'];
    applyCostmap!: NavigationPanel['applyCostmap'];
    private state: State = { mode: '', posing: false, waypoints: 0, slam: 'idle' };
    private status: Level = ['-'];
    private lines: string[] = [];
    private costmap = Object.fromEntries(Object.entries(COSTMAP).map(([field, [, value]]) => [field, value])) as CostmapValues;
    private changed = new Set<string>();
    private applied = '';
    @query('.goal') private goal!: HTMLElement | null;
    @query('.left') private left!: HTMLElement;
    @query('.targets') private targets!: HTMLElement;
    @query('.choices') private choiceBox!: HTMLElement;
    @query('.hint') private hint!: HTMLElement;
    @query('.pose') private poseRow!: HTMLElement;
    @query('.preview') private previewButton!: HTMLElement;
    @query('.move') private moveButton!: HTMLElement;
    @query('.waypoint') private waypointButton!: HTMLElement;
    @queryAll('.needs-waypoints') private needsWaypoints!: NodeListOf<HTMLButtonElement>;
    @query('.count') private count!: HTMLElement;
    @queryAll('.value-button') private values!: NodeListOf<HTMLButtonElement>;
    @query('.applied') private appliedText!: HTMLElement;

    @onConnectedBody
    render() {
      return `
        <style>
          srf-nav-navigation, srf-nav-navigation .choices { display: contents; }
          srf-nav-navigation .left { font-size: 11px; margin: 2px 0 6px; }
          srf-nav-navigation .targets { font-size: 11px; white-space: pre; margin: 2px 0 6px; }
          srf-nav-navigation .hint { font-size: 11px; line-height: 1.4; }
          srf-nav-navigation .heading { margin: 14px 0 8px; padding-bottom: 4px; border-bottom: 1px solid var(--line); font-weight: 600; }
          srf-nav-navigation .count { font-size: 11px; margin-top: 6px; }
        </style>
        <div class="field"><label>${t('srf-nav.navigation.goal_2')}</label><div class="value goal">-</div></div>
        <div class="muted left" hidden></div>
        <div class="muted targets" hidden></div>
        <div class="choices"></div>
        <div class="muted hint"></div>
        <div class="heading">${t('srf-nav.navigation.position_localization')}</div>
        <div class="btn-row pose"><button type="button" class="stop danger">${t('srf-nav.navigation.cancel_stop')}</button></div>
        <div class="heading">${t('srf-nav.navigation.one_goal_click_the_map')}</div>
        <div class="btn-row">
          <button type="button" class="preview">${t('srf-nav.navigation.preview_path')}</button>
          <button type="button" class="move">${t('srf-nav.navigation.go')}</button>
        </div>
        <div class="heading">${t('srf-nav.navigation.several_goals_waypoints')}</div>
        <div class="btn-row">
          <button type="button" class="waypoint">${t('srf-nav.navigation.add_waypoints')}</button>
          <button type="button" class="needs-waypoints preview-all" disabled>${t('srf-nav.navigation.preview_path')}</button>
          <button type="button" class="needs-waypoints go-all primary" disabled>${t('srf-nav.navigation.start')}</button>
          <button type="button" class="needs-waypoints clear" disabled>${t('srf-nav.navigation.clear')}</button>
        </div>
        <div class="muted count"></div>
        <div class="heading">costmap</div>
        <div class="moveit-grid">${Object.entries(COSTMAP).map(([field, [label]]) => `
          <div class="moveit-field"><label>${label}</label><button type="button" class="value-button" data-field="${field}"></button></div>`).join('')}
        </div>
        <div class="btn-row"><button type="button" class="apply primary">${t('srf-nav.navigation.apply_costmap')}</button></div>
        <div class="muted applied"></div>
      `;
    }

    show(state: State) {
      this.state = state;
      this.drawState();
    }

    showStatus(...status: Level) {
      this.status = status;
      this.draw();
    }

    showLeft(distance: number | null) {
      if (!this.goal) return;
      this.left.hidden = distance === null;
      if (distance !== null) say(this.left, t('srf-nav.navigation.left_to_the_goal', distance.toFixed(1)));
    }

    showTargets(lines: string[]) {
      this.lines = lines;
      this.draw();
    }

    showCostmap(values: Partial<CostmapValues>) {
      for (const [field, value] of Object.entries(values)) {
        if (!this.changed.has(field) && Number.isFinite(Number(value))) this.costmap[field as Field] = Number(value);
      }
      this.draw();
    }

    showApplied(text: string) {
      this.applied = text;
      this.draw();
    }

    /** also when it was told before there was a body: a latched topic comes at once */
    @onConnectedAfter
    draw() {
      if (!this.goal) return;
      setLevel(this.goal, ...this.status);
      this.targets.hidden = !this.lines.length;
      this.targets.textContent = this.lines.join('\n');
      if (!this.choiceBox.children.length) this.choiceBox.append(...this.choices);
      if (this.pose.parentNode !== this.poseRow) this.poseRow.prepend(this.pose);
      for (const button of this.values) {
        button.textContent = String(this.costmap[button.dataset.field as Field]);
        say(button, t('srf-nav.navigation.click_to_change_it'), 'title');
      }
      this.appliedText.textContent = this.applied;
      this.drawState();
    }

    /** apart from draw(): it comes several times a second, and text that is being selected must stay */
    private drawState() {
      if (!this.goal) return;
      const { mode, posing, waypoints, slam } = this.state;
      this.previewButton.classList.toggle('primary', mode === 'preview');
      this.moveButton.classList.toggle('primary', mode === 'move');
      this.waypointButton.classList.toggle('primary', mode === 'waypoint');
      for (const button of this.needsWaypoints) button.disabled = !waypoints;
      const drag = (key: string) => t((tr) => `${tr(key)} · ${tr('srf-nav.navigation.3d_view_press_and_drag')}`);
      say(this.hint, posing ? t('srf-nav.navigation.press_and_drag_on_the')
        : mode === 'preview' ? drag('srf-nav.navigation.click_the_map_only_plans')
          : mode === 'move' ? drag('srf-nav.navigation.click_the_map_goes_to')
            : mode === 'waypoint' ? t('srf-nav.navigation.click_the_map_adds_a')
              : t('srf-nav.navigation.choose_a_mode_position_one'));
      say(this.count, t((tr) => tr('srf-nav.navigation.waypoints_4', waypoints) + (slam === 'localization' ? '' : ` · SLAM: ${slam}`)));
    }

    @eventClickDelegateLight('.stop')
    onStop() { this.stop(); }

    @eventClickDelegateLight('.preview')
    onPreview() { this.single(true); }

    @eventClickDelegateLight('.move')
    onMove() { this.single(false); }

    @eventClickDelegateLight('.waypoint')
    onWaypoint() { this.addWaypoints(); }

    @eventClickDelegateLight('.preview-all')
    onPreviewAll() { this.sendWaypoints(true); }

    @eventClickDelegateLight('.go-all')
    onGoAll() { this.sendWaypoints(false); }

    @eventClickDelegateLight('.clear')
    onClear() { this.clearWaypoints(); }

    // a window and not an input: a value that is being typed is not written over by the one of the node
    @eventClickDelegateLight('.value-button')
    async onValue(event: Event) {
      const field = (event.target as Element).closest<HTMLElement>('.value-button')!.dataset.field as Field;
      const next = await this.ask(COSTMAP[field][0], this.costmap[field]);
      if (next === null) return;
      this.costmap[field] = next;
      this.changed.add(field);
      this.draw();
    }

    @eventClickDelegateLight('.apply')
    onApply() { this.applyCostmap({ ...this.costmap }); }
  }

  return tagName;
};
