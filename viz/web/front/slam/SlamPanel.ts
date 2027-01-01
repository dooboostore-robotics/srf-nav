// <srf-nav-slam>: SLAM and the collision monitor on and off for every target, one line for each target when there are several, and the setup in use. SlamPlugin.ts hands the state over
import { elementDefine, eventClickDelegateLight, onConnectedAfter, onConnectedBody, query } from '@dooboostore/simple-web-component';
import { drawSlamConfig } from 'srf-map';
import { say, t, type Said } from 'srf-viz/i18n';
import { setLevel } from 'srf-viz/util';

type Config = Parameters<typeof drawSlamConfig>[1];
/** what setLevel takes */
type Level = [text: Said, level?: 'ok' | 'warn' | 'bad' | ''];

export interface SlamPanel extends HTMLElement {
  /** the same service call to every target. Fails with what the Apps answered */
  toTargets<T>(method: string, params: object, ok: (value: T) => boolean | undefined): Promise<unknown>;
  /** every target stops making the map by itself. Fails with what the Apps answered */
  stopExploring(): Promise<unknown>;
  /** slam_status */
  showMode(mode: string): void;
  /** collision_status */
  showCollision(status: string): void;
  /** explore_status. Only an App that can make the map by itself says it */
  showExplore(status: string): void;
  /** one line for each target. Empty: there is only one */
  showTargets(lines: string[]): void;
  showConfig(config: Config): void;
  /** another App is looked at: what the one before said is gone */
  clear(): void;
}

export default (w: Window) => {
  const tagName = 'srf-nav-slam';
  if (w.customElements.get(tagName)) return tagName;

  @elementDefine(tagName, { window: w })
  class SlamPanelImpl extends w.HTMLElement implements SlamPanel {
    toTargets!: SlamPanel['toTargets'];
    stopExploring!: SlamPanel['stopExploring'];
    private mode = 'idle';
    private collision = true;
    private modeSaid: Level = ['-'];
    private collisionSaid: Level = ['-'];
    private explore = '';
    private exploreSaid: Level = ['-'];
    private lines: string[] = [];
    private config: Config = null;
    @query('.mode') private modeText!: HTMLElement | null;
    @query('.collision') private collisionText!: HTMLElement;
    @query('.targets') private targets!: HTMLElement;
    @query('.slam-switch') private slamSwitch!: HTMLButtonElement;
    @query('.collision-switch') private collisionSwitch!: HTMLButtonElement;
    @query('.explore-field') private exploreField!: HTMLElement;
    @query('.explore') private exploreText!: HTMLElement;
    @query('.explore-switch') private exploreSwitch!: HTMLButtonElement;
    @query('.setup') private setup!: HTMLElement;

    @onConnectedBody
    render() {
      return `
        <style>
          srf-nav-slam { display: contents; }
          srf-nav-slam .targets { font-size: 11px; white-space: pre; margin: 2px 0 6px; }
        </style>
        <div class="field"><label>SLAM</label><div class="value mode">-</div></div>
        <div class="field"><label>${t('srf-nav.slam.collision_monitor_2')}</label><div class="value collision">-</div></div>
        <div class="field explore-field" hidden><label>${t('srf-nav.slam.explore')}</label><div class="value explore">-</div></div>
        <div class="muted targets" hidden></div>
        <div class="btn-row">
          <button type="button" class="slam-switch">${t('srf-nav.slam.start_slam')}</button>
          <button type="button" class="collision-switch primary">${t('srf-nav.slam.collision_monitor_on')}</button>
        </div>
        <div class="btn-row"><button type="button" class="explore-switch" title="${t('srf-nav.slam.explore_what')}" hidden></button></div>
        <div class="setup"></div>
      `;
    }

    showMode(mode: string) {
      this.mode = mode;
      this.modeSaid = [mode, mode === 'mapping' ? 'ok' : ''];
      this.draw();
    }

    showCollision(status: string) {
      const on = status.match(/enabled=([01])/)?.[1];
      if (on) this.collision = on === '1';
      this.collisionSaid = !on ? [status || '-'] : this.collision ? [t('srf-nav.slam.on'), 'ok'] : [t('srf-nav.slam.off'), 'warn'];
      this.draw();
    }

    showExplore(status: string) {
      const left = status.match(/frontiers=(\d+)/)?.[1];
      this.explore = status;
      this.exploreSaid = this.exploring ? [left ? t('srf-nav.slam.exploring_left', left) : t('srf-nav.slam.exploring'), 'ok']
        : status === 'complete' ? [t('srf-nav.slam.explore_complete'), 'ok'] : status === 'idle' ? ['-'] : status === 'cancelled' ? [t('srf-nav.slam.explore_cancelled')]
        : status === 'time' ? [t('srf-nav.slam.explore_time'), 'warn'] : status === 'no_map' ? [t('srf-nav.slam.explore_no_map'), 'bad'] : status === 'no_tf' ? [t('srf-nav.slam.explore_no_tf'), 'bad'] : [status];
      this.draw();
    }
    private get exploring() { return this.explore.startsWith('exploring'); }

    showTargets(lines: string[]) {
      this.lines = lines;
      this.draw();
    }

    showConfig(config: Config) {
      this.config = config;
      this.draw();
    }

    clear() {
      this.mode = 'idle';
      this.explore = '';
      this.modeSaid = this.collisionSaid = this.exploreSaid = ['-'];
      this.draw();
    }

    /** also when it was told before there was a body: a latched topic comes at once */
    @onConnectedAfter
    draw() {
      if (!this.modeText) return;
      setLevel(this.modeText, ...this.modeSaid);
      setLevel(this.collisionText, ...this.collisionSaid);
      setLevel(this.exploreText, ...this.exploreSaid);
      this.exploreField.hidden = this.exploreSwitch.hidden = !this.explore;
      this.targets.hidden = !this.lines.length;
      this.targets.textContent = this.lines.join('\n');
      const running = this.mode === 'mapping';  // 이미 매핑 중이면 버튼이 Stop SLAM 으로 보여야 한다
      const waiting = Boolean(this.config?.nodes.length) && !this.config!.started;  // 노드가 아직 없다: 시작은 그 앱의 단추로
      say(this.slamSwitch, running ? t('srf-nav.slam.stop_slam') : t('srf-nav.slam.start_slam'));
      say(this.slamSwitch, waiting ? t('srf-nav.slam.this_app_has_not_started') : '', 'title');
      this.slamSwitch.classList.toggle('danger', running);
      this.slamSwitch.disabled = waiting;
      say(this.exploreSwitch, this.exploring ? t('srf-nav.slam.explore_stop') : t('srf-nav.slam.explore_start'));
      this.exploreSwitch.classList.toggle('danger', this.exploring);
      this.exploreSwitch.disabled = waiting && !this.exploring;
      say(this.collisionSwitch, this.collision ? t('srf-nav.slam.collision_monitor_on') : t('srf-nav.slam.collision_monitor_off'));
      this.collisionSwitch.classList.toggle('primary', this.collision);
      this.collisionSwitch.classList.toggle('danger', !this.collision);
      drawSlamConfig(this.setup, this.config);
    }

    @eventClickDelegateLight('.slam-switch')
    async onSlam() {
      const mode = this.mode === 'mapping' ? 'idle' : 'mapping';
      this.modeSaid = [`slam_mode: ${mode}`, 'warn'];  // 먼저: 답보다 slam_status 가 먼저 올 수 있다
      this.draw();
      try {
        await this.toTargets('map/slam_mode', { mode }, (value: { ok: boolean }) => value.ok);
      } catch (error) {
        this.modeSaid = [t('srf-nav.slam.slam_mode_not_changed_2', (error as Error).message), 'bad'];
        this.draw();
      }
    }

    @eventClickDelegateLight('.explore-switch')
    async onExplore() {
      const ok = (value: { ok: boolean }) => value.ok;
      try {
        if (this.exploring) return await this.stopExploring();
        if (this.mode !== 'mapping') await this.toTargets('map/slam_mode', { mode: 'mapping' }, ok);
        await this.toTargets('nav/explore', {}, ok);
      } catch (error) {
        this.exploreSaid = [t('srf-nav.slam.explore_failed', (error as Error).message), 'bad'];
        this.draw();
      }
    }

    @eventClickDelegateLight('.collision-switch')
    async onCollision() {
      const enabled = !this.collision;
      try {
        await this.toTargets('params/set', { node: 'collision_monitor', parameters: { enabled } }, (value: { results?: SrfViz.ParameterResult[] }) => value.results?.every((item) => item.successful));
        this.collision = enabled;
      } catch (error) {
        this.collisionSaid = [t('srf-nav.slam.collision_monitor_not_changed_2', (error as Error).message), 'bad'];
      }
      this.draw();
    }
  }

  return tagName;
};
